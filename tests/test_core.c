/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the core sequences (src/imu_core.c) against the simulated
 * ASM330LHH: bring-up, reconfiguration, shutdown, re-init and the
 * self-test, through ST's register driver and the bus seam.
 *
 * The expected register writes are worked out from the ASM330LHH
 * datasheet (DS), AN5296 (Figures 25 and 26 for the self-test) and the
 * way ST's setters read and write registers, not taken from the code.
 * A bus wrapper counts every transfer, logs the successful writes, can
 * fail one transfer on demand, and can let virtual time pass during each
 * transfer. After every sequence the simulator must report no rule
 * violation.
 */

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "asm330lhh_sim.h"
#include "imu.h"
#include "imu_core.h"
#include "imu_log.h"
#include "t.h"

#define MAX_WRITES 256
#define TICK_US	   25
#define MAX_RECS   8192

struct wrec {
	uint8_t reg;
	uint8_t len;
	uint8_t data[5];
};

static struct env {
	struct asm330lhh_sim sim;
	struct wrec w[MAX_WRITES]; /* successful writes, in order */
	size_t nw;
	uint32_t nxfer;	     /* transfers seen, failed ones included */
	int64_t fail_at;     /* first transfer number to refuse, or -1 */
	uint32_t fail_n;     /* transfers to refuse from there on */
	bool distinct;	     /* refusals give EBUSY, then EACCES */
	uint32_t nfail;	     /* transfers refused so far */
	bool injecting;	     /* the current transfer is being refused */
	uint32_t reads[256]; /* reads per start register */
	uint8_t last_wreg, last_wval; /* the last successful write */
	uint32_t st_on_waits;	      /* 100 ms waits after self-test on */
	uint32_t sensor_on_waits;     /* 100 ms waits after a sensor on */
	uint32_t xfer_us; /* virtual time that passes in each transfer */
	uint32_t byte_us; /* and per byte of a FIFO data read */
	bool stuck_boot;  /* CTRL3_C always reads with BOOT set */
	bool stuck_reset; /* after the reboot, SW_RESET never clears */
	uint8_t fail_reg; /* register of the transfer refused last */
	bool fail_write;

	uint32_t arm_calls, disarm_calls;
	uint8_t arm_ctrl1, arm_ctrl2, arm_int2; /* chip registers at arm */
	uint32_t drain_calls;
	uint8_t drain_ctrl1, drain_ctrl2; /* chip registers at the last drain */
	size_t drain_level;		  /* FIFO words at the last drain */

	/*
	 * After bump_after accelerometer reads with its self-test on, the
	 * accelerometer input moves by bump_ug on every axis, so the five
	 * samples the core adds up are not all the same.
	 */
	uint32_t bump_after;
	int32_t bump_ug;
	uint32_t st_xl_reads;

	/* The FIFO path. */
	bool real_drain; /* the drain hook runs imu_core_drain() */
	struct imu_record rec[MAX_RECS]; /* records handed on, in order */
	size_t nrec;
	uint32_t record_calls; /* records hook calls */
	size_t max_data_len;   /* longest FIFO data read, in bytes */
	uint32_t data_reads;   /* FIFO data reads */
	uint32_t mores;	       /* drains that asked to be called again */
	uint32_t drain_errors; /* failed imu_core_drain() calls */
} e;

static struct imu_core core;
static unsigned int log_lines;
static char log_last[128];

/* The errno a refused transfer returns. */
static int
fail_errno(int err)
{
	if (!e.injecting || err == 0 || !e.distinct)
		return (err);
	return (e.nfail++ == 0 ? EBUSY : EACCES);
}

/* The core logs through the driver's imu_log(); the tests keep the text. */
void
imu_log(int level, const char *fmt, ...)
{
	va_list ap;

	(void)level;
	va_start(ap, fmt);
	(void)vsnprintf(log_last, sizeof(log_last), fmt, ap);
	va_end(ap);
	log_lines++;
}

static void
xfer_pre(uint8_t reg, size_t len)
{
	e.injecting = e.fail_at >= 0 && e.nxfer >= (uint32_t)e.fail_at &&
	    e.nxfer - (uint32_t)e.fail_at < e.fail_n;
	if (e.injecting)
		sim_fault_nack(&e.sim, 1);
	e.nxfer++;
	if (e.xfer_us != 0)
		sim_advance_us(&e.sim, e.xfer_us);
	if (e.byte_us != 0 && reg == SIM_REG_FIFO_DATA_OUT_TAG)
		sim_advance_us(&e.sim, (uint64_t)e.byte_us * len);
}

static int
bus_read(void *arg, uint8_t reg, uint8_t *buf, size_t len)
{
	int err;

	(void)arg;
	xfer_pre(reg, len);
	err = fail_errno(sim_read(&e.sim, reg, buf, len));
	e.reads[reg]++;
	if (reg == SIM_REG_FIFO_DATA_OUT_TAG) {
		e.data_reads++;
		if (len > e.max_data_len)
			e.max_data_len = len;
	}
	if (err == 0 && reg == SIM_REG_OUTX_L_A && e.bump_after != 0 &&
	    (e.sim.reg[SIM_REG_CTRL5_C] & 3) == 1 &&
	    ++e.st_xl_reads == e.bump_after) {
		int32_t a[3], g[3];
		size_t k;

		for (k = 0; k < 3; k++) {
			a[k] = e.sim.accel_ug[k] + e.bump_ug;
			g[k] = e.sim.gyro_mdps[k];
		}
		sim_set_motion(&e.sim, a, g);
	}
	if (err != 0) {
		e.fail_reg = reg;
		e.fail_write = false;
	} else if (reg == SIM_REG_CTRL3_C && len == 1) {
		if (e.stuck_boot)
			buf[0] |= 0x80;
		if (e.stuck_reset && e.sim.cnt.boots > 0)
			buf[0] |= 0x01;
	}
	return (err);
}

static int
bus_write(void *arg, uint8_t reg, const uint8_t *buf, size_t len)
{
	struct wrec *w;
	int err;

	(void)arg;
	xfer_pre(reg, len);
	err = fail_errno(sim_write(&e.sim, reg, buf, len));
	if (err == 0 && len == 1) {
		e.last_wreg = reg;
		e.last_wval = buf[0];
	}
	if (err != 0) {
		e.fail_reg = reg;
		e.fail_write = true;
	}
	if (err == 0 && e.nw < MAX_WRITES) {
		w = &e.w[e.nw++];
		w->reg = reg;
		w->len = (uint8_t)len;
		memcpy(w->data, buf,
		    len < sizeof(w->data) ? len : sizeof(w->data));
	}
	return (err);
}

static void
bus_delay_us(void *arg, uint32_t us)
{
	(void)arg;
	if (us >= 100000 && e.last_wreg == SIM_REG_CTRL5_C && e.last_wval != 0)
		e.st_on_waits++;
	if (us >= 100000 &&
	    ((e.last_wreg == SIM_REG_CTRL1_XL && e.last_wval == 0x38) ||
		(e.last_wreg == SIM_REG_CTRL2_G && e.last_wval == 0x5c)))
		e.sensor_on_waits++;
	sim_delay_us(&e.sim, us);
}

static uint64_t
bus_now_ns(void *arg)
{
	(void)arg;
	return (sim_now_ns(&e.sim));
}

static const struct imu_bus_ops ops = {
	.read = bus_read,
	.write = bus_write,
	.delay_us = bus_delay_us,
	.now_ns = bus_now_ns,
};

static int
hook_arm(void *arg, bool arm)
{
	(void)arg;
	if (!arm) {
		e.disarm_calls++;
		return (0);
	}
	if (e.arm_calls++ == 0) {
		e.arm_ctrl1 = e.sim.reg[SIM_REG_CTRL1_XL];
		e.arm_ctrl2 = e.sim.reg[SIM_REG_CTRL2_G];
		e.arm_int2 = e.sim.reg[SIM_REG_INT2_CTRL];
	}
	return (0);
}

/* Drains as the chip thread will: again while the core asks for more. */
static int
drain_all(void)
{
	bool more;
	int err;

	do {
		err = imu_core_drain(&core, &more);
		if (more)
			e.mores++;
	} while (err == 0 && more);
	if (err != 0)
		e.drain_errors++;
	return (err);
}

static int
hook_drain(void *arg)
{
	bool more;
	int err;

	(void)arg;
	e.drain_calls++;
	e.drain_ctrl1 = e.sim.reg[SIM_REG_CTRL1_XL];
	e.drain_ctrl2 = e.sim.reg[SIM_REG_CTRL2_G];
	e.drain_level = sim_fifo_level(&e.sim);
	if (!e.real_drain)
		return (0);
	if (core.running)
		return (drain_all());
	/* With the sensors off, one call reads the FIFO empty. */
	err = imu_core_drain(&core, &more);
	T_ASSERT(!more);
	if (err == 0)
		T_EQ_U32(sim_fifo_level(&e.sim), 0);
	return (err);
}

static void
hook_records(void *arg, const struct imu_record *r, size_t n)
{
	(void)arg;
	e.record_calls++;
	T_ASSERT(n > 0);
	while (n-- > 0 && e.nrec < MAX_RECS)
		e.rec[e.nrec++] = *r++;
}

static const struct imu_core_hooks hooks = {
	.int_arm = hook_arm,
	.drain = hook_drain,
	.records = hook_records,
};

static void
fresh_part(const struct imu_part *part)
{
	struct imu_core_hooks h = hooks;

	memset(&e, 0, sizeof(e));
	sim_init(&e.sim);
	e.fail_at = -1;
	e.fail_n = 1;
	log_lines = 0;
	log_last[0] = '\0';
	imu_core_init(&core, part, &ops, &e, &h);
}

static void
fresh(void)
{
	fresh_part(&imu_part_asm330lhh);
}

/* A configuration from plain numbers, so tests do not use the tables. */
static struct imu_config
config(uint32_t odr_mhz, uint32_t afs, uint32_t gfs, uint32_t wm,
    uint32_t temp_mhz, uint32_t dec)
{
	struct imu_config c;

	c.size = sizeof(c);
	c.odr_mhz = odr_mhz;
	c.accel_fs_g = afs;
	c.gyro_fs_dps = gfs;
	c.watermark = wm;
	c.temp_mhz = temp_mhz;
	c.ts_decimation = dec;
	return (c);
}

static struct imu_config
dflt(void)
{
	return (config(104000, 4, 500, 30, 1600, 1));
}

static void
no_rules(const char *where)
{
	if (!T_EQ_U32(e.sim.cnt.rule_violations, 0))
		t_diag("%s: %s", where, e.sim.rule != NULL ? e.sim.rule : "?");
}

/* Compares n logged writes, from index first, with the expected ones. */
static void
writes_are(size_t first, const struct wrec *x, size_t n)
{
	size_t i;
	bool ok;

	if (!T_ASSERT(e.nw >= first + n))
		return;
	for (i = 0; i < n; i++) {
		ok = e.w[first + i].reg == x[i].reg &&
		    e.w[first + i].len == x[i].len &&
		    memcmp(e.w[first + i].data, x[i].data, x[i].len) == 0;
		if (!T_ASSERT(ok))
			t_diag("write %zu: got reg %02x len %u byte0 %02x, "
			       "want reg %02x len %u byte0 %02x",
			    i, e.w[first + i].reg, e.w[first + i].len,
			    e.w[first + i].data[0], x[i].reg, x[i].len,
			    x[i].data[0]);
	}
}

/*
 * The writes of a bring-up with the default configuration, in order. The
 * values are the bytes of the datasheet registers for 104 Hz, +-4 g,
 * +-500 dps, watermark 30, temperature 1.6 Hz, a timestamp word in every
 * slot. Where a setter changes one field of a register, ST writes the
 * register back after each field, so FIFO_CTRL3 and FIFO_CTRL4 are
 * written several times on the way to their final value.
 */
static const struct wrec bringup_writes[] = {
	{ 0x10, 1, { 0x00 } }, /* CTRL1_XL: accelerometer off */
	{ 0x11, 1, { 0x00 } }, /* CTRL2_G: gyroscope off */
	{ 0x12, 1, { 0x84 } }, /* CTRL3_C: BOOT */
	{ 0x12, 1, { 0x05 } }, /* CTRL3_C: SW_RESET */
	{ 0x12, 1, { 0x44 } }, /* CTRL3_C: BDU, IF_INC */
	{ 0x18, 1, { 0xe2 } }, /* CTRL9_XL: DEVICE_CONF */
	{ 0x19, 1, { 0x20 } }, /* CTRL10_C: TIMESTAMP_EN */
	{ 0x42, 1, { 0xaa } }, /* TIMESTAMP2: reset the counter */
	{ 0x0a, 1, { 0x00 } }, /* FIFO_CTRL4: bypass */
	{ 0x07, 1, { 0x1e } }, /* FIFO_CTRL1: WTM 30 */
	{ 0x08, 1, { 0x00 } }, /* FIFO_CTRL2: WTM8 0 */
	{ 0x09, 1, { 0x04 } }, /* FIFO_CTRL3: BDR_XL 104 Hz */
	{ 0x09, 1, { 0x44 } }, /* FIFO_CTRL3: BDR_GY 104 Hz */
	{ 0x0a, 1, { 0x10 } }, /* FIFO_CTRL4: temperature 1.6 Hz */
	{ 0x0a, 1, { 0x50 } }, /* FIFO_CTRL4: timestamp every slot */
	{ 0x0a, 1, { 0x56 } }, /* FIFO_CTRL4: continuous */
	{ 0x0e, 1, { 0x08 } }, /* INT2_CTRL: FIFO threshold */
	{ 0x5f, 1, { 0x00 } }, /* MD2_CFG */
	{ 0x58, 1, { 0x80 } }, /* INT_CFG1: INTERRUPTS_ENABLE */
	{ 0x10, 1, { 0x08 } }, /* CTRL1_XL: +-4 g */
	{ 0x11, 1, { 0x04 } }, /* CTRL2_G: +-500 dps */
	{ 0x10, 1, { 0x48 } }, /* CTRL1_XL: 104 Hz on */
	{ 0x11, 1, { 0x44 } }, /* CTRL2_G: 104 Hz on */
};

#define NBRINGUP (sizeof(bringup_writes) / sizeof(bringup_writes[0]))

static void
test_cfg_check(void)
{
	const struct imu_part *p = &imu_part_asm330lhh;
	struct imu_config c;

	c = dflt();
	T_EQ_U32(imu_core_cfg_check(p, &c), 0);
	imu_core_default_config(&c);
	T_EQ_U32(c.size, sizeof(c));
	T_EQ_U32(c.odr_mhz, 104000);
	T_EQ_U32(c.accel_fs_g, 4);
	T_EQ_U32(c.gyro_fs_dps, 500);
	T_EQ_U32(c.watermark, 30);
	T_EQ_U32(c.temp_mhz, 1600);
	T_EQ_U32(c.ts_decimation, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), 0);

	/* The ends of every range are allowed. */
	c = config(12500, 2, 125, 1, 0, 32);
	T_EQ_U32(imu_core_cfg_check(p, &c), 0);
	c = config(416000, 16, 4000, 511, 52000, 8);
	T_EQ_U32(imu_core_cfg_check(p, &c), 0);

	/* ODR above 416 Hz, or not a rate the chip has. */
	c = config(833000, 4, 500, 30, 1600, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	c = config(100000, 4, 500, 30, 1600, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	c = config(0, 4, 500, 30, 1600, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	/* Full scales. */
	c = config(104000, 3, 500, 30, 1600, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	c = config(104000, 4, 600, 30, 1600, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	/* Watermark 1 to 511 words. */
	c = config(104000, 4, 500, 0, 1600, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	c = config(104000, 4, 500, 512, 1600, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	/* Temperature batch: a rate the chip has, no faster than the ODR. */
	c = config(104000, 4, 500, 30, 2000, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	c = config(26000, 4, 500, 30, 52000, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	c = config(12500, 4, 500, 30, 12500, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), 0);
	c = config(12500, 4, 500, 30, 52000, 1);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	/* Timestamp decimation. */
	c = config(104000, 4, 500, 30, 1600, 0);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	c = config(104000, 4, 500, 30, 1600, 4);
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	/* The size field. */
	c = dflt();
	c.size = sizeof(c) + 4;
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
	c.size = 0;
	T_EQ_U32(imu_core_cfg_check(p, &c), EINVAL);
}

/* A bad configuration is refused before anything goes on the bus. */
static void
test_bad_config_no_io(void)
{
	struct imu_config c = config(104000, 4, 500, 0, 1600, 1);
	struct imu_selftest r;

	fresh();
	T_EQ_U32(imu_core_start(&core, &c), EINVAL);
	T_EQ_U32(e.nxfer, 0);
	T_ASSERT(!core.running);
	c = dflt();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	e.nxfer = 0;
	c.odr_mhz = 1;
	T_EQ_U32(imu_core_reconfig(&core, &c), EINVAL);
	T_EQ_U32(e.nxfer, 0);
	T_ASSERT(core.running);
	T_EQ_U32(e.sim.reg[SIM_REG_CTRL1_XL], 0x48);

	/* Nothing to reconfigure, re-init or test before a start. */
	fresh();
	c = dflt();
	T_EQ_U32(imu_core_reconfig(&core, &c), EINVAL);
	T_EQ_U32(imu_core_reinit(&core), EINVAL);
	T_EQ_U32(imu_core_check(&core, &(bool) { false }), EINVAL);
	T_EQ_U32(imu_core_selftest(&core, &r), EINVAL);
	T_EQ_U32(e.nxfer, 0);
}

static void
test_start_golden(void)
{
	struct imu_config c = dflt();
	struct asm330lhh_sim *s;
	bool match = false;

	fresh();
	e.xfer_us = 200; /* the chip turns the sensors on one after the other */
	s = &e.sim;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	T_EQ_U32(e.nw, NBRINGUP);
	writes_are(0, bringup_writes, NBRINGUP);
	no_rules("start");
	T_ASSERT(core.running);
	T_EQ_U32(core.bringups, 1);
	T_EQ_U32(core.next_flags, 0);

	/* What the chip holds now: the registers of the DS for this set-up. */
	T_EQ_U32(s->reg[SIM_REG_CTRL1_XL], 0x48);
	T_EQ_U32(s->reg[SIM_REG_CTRL2_G], 0x44);
	T_EQ_U32(s->reg[SIM_REG_CTRL3_C], 0x44);
	T_EQ_U32(s->reg[SIM_REG_CTRL9_XL], 0xe2);
	T_EQ_U32(s->reg[SIM_REG_CTRL10_C], 0x20);
	T_EQ_U32(s->reg[SIM_REG_FIFO_CTRL1], 30);
	T_EQ_U32(s->reg[SIM_REG_FIFO_CTRL3], 0x44);
	T_EQ_U32(s->reg[SIM_REG_FIFO_CTRL4], 0x56);
	T_EQ_U32(s->reg[SIM_REG_INT2_CTRL], 0x08);
	T_EQ_U32(s->reg[SIM_REG_INT1_CTRL], 0);
	T_EQ_U32(s->reg[SIM_REG_INT_CFG1], 0x80);

	/* The accelerometer came on before the gyroscope. */
	T_ASSERT(s->xl_on_osc < s->g_on_osc);
	T_EQ_U32(s->cnt.boots, 1);
	T_EQ_U32(s->cnt.sw_resets, 1);
	T_EQ_U32(imu_core_check(&core, &match), 0);
	T_ASSERT(match);
}

/* The event is armed before the chip is told to drive INT2. */
static void
test_start_arm_hook(void)
{
	struct imu_config c = dflt();

	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	T_EQ_U32(e.arm_calls, 1);
	T_EQ_U32(e.arm_int2, 0);
	T_EQ_U32(e.arm_ctrl1, 0);
	T_EQ_U32(e.arm_ctrl2, 0);
	T_EQ_U32(e.disarm_calls, 0);
	/* The FIFO is already set up by then, so no word can be missed. */
	T_EQ_U32(e.sim.cnt.words_in, 0);
}

static void
test_start_probe(void)
{
	struct imu_config c = dflt();
	struct imu_part other = imu_part_asm330lhh;

	/* No answer: nothing is written after the probe. */
	fresh();
	e.fail_at = 0;
	T_EQ_U32(imu_core_start(&core, &c), EIO);
	T_EQ_U32(e.nxfer, 1);
	T_EQ_U32(e.nw, 0);
	T_ASSERT(!core.running);
	T_ASSERT(strstr(log_last, "errno 5") != NULL);

	/* Another chip. */
	other.who_am_i = 0x6a;
	fresh_part(&other);
	T_EQ_U32(imu_core_start(&core, &c), ENODEV);
	T_EQ_U32(e.nxfer, 1);
	T_EQ_U32(e.nw, 0);
	T_ASSERT(strstr(log_last, "0x6b") != NULL);
	T_ASSERT(strstr(log_last, "0x6a") != NULL);
	no_rules("probe");
}

/*
 * A transfer that fails anywhere in the bring-up ends it with that
 * error and leaves nothing behind that the chip counts as a rule
 * violation; a later start brings the chip up.
 */
static void
test_start_nack_every_step(void)
{
	struct imu_config c = dflt();
	uint32_t total, k;
	bool match;

	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	total = e.nxfer;
	T_ASSERT(total > 40);

	for (k = 0; k < total; k++) {
		fresh();
		e.fail_at = k;
		if (!T_EQ_U32(imu_core_start(&core, &c), EIO)) {
			t_diag("failing transfer %u", k);
			continue;
		}
		T_ASSERT(!core.running);
		no_rules("failed start");
		/* The next try is a second later, as the recovery tick. */
		sim_advance_us(&e.sim, 1000000);
		match = false;
		if (!T_EQ_U32(imu_core_start(&core, &c), 0) ||
		    !T_EQ_U32(imu_core_check(&core, &match), 0) ||
		    !T_ASSERT(match))
			t_diag("retry after failing transfer %u", k);
		no_rules("retry");
	}
}

/* A reboot or reset that never finishes is an error, not a hang. */
static void
test_start_timeouts(void)
{
	struct imu_config c = dflt();

	fresh();
	e.stuck_boot = true;
	T_EQ_U32(imu_core_start(&core, &c), ETIMEDOUT);
	T_ASSERT(strstr(log_last, "reboot") != NULL);
	/* The probe, the power-down, BOOT, then 15 polls and no more. */
	T_EQ_U32(e.nxfer, 1 + 2 + 2 + 15);
	T_ASSERT(!core.running);
	no_rules("stuck boot");

	fresh();
	e.stuck_reset = true;
	T_EQ_U32(imu_core_start(&core, &c), ETIMEDOUT);
	T_ASSERT(strstr(log_last, "software reset") != NULL);
	T_ASSERT(!core.running);
	no_rules("stuck reset");
	/* Nothing after the reset was written. */
	T_ASSERT(e.sim.reg[SIM_REG_CTRL9_XL] == 0xe0);
}

static void
test_ts_freq_fine(void)
{
	struct imu_config c = dflt();

	fresh();
	sim_set_freq_fine(&e.sim, 10);
	T_EQ_U32(imu_core_start(&core, &c), 0);
	T_EQ_I64(core.freq_fine, 10);

	fresh();
	sim_set_freq_fine(&e.sim, -10);
	T_EQ_U32(imu_core_start(&core, &c), 0);
	T_EQ_I64(core.freq_fine, -10);
	no_rules("freq fine");
}

/* The timestamp counter is zero at the start and counts from there. */
static void
test_start_timestamp(void)
{
	struct imu_config c = dflt();
	uint32_t t;

	fresh();
	sim_set_timestamp(&e.sim, 123456);
	T_EQ_U32(imu_core_start(&core, &c), 0);
	T_EQ_U32(e.sim.ts, 0);
	sim_advance_us(&e.sim, 100000);
	T_EQ_U32(imu_core_time_now(&core, &t), 0);
	T_EQ_U32(t, 4000);

	/* Near the top: the raw value comes back, the caller unwraps. */
	sim_set_timestamp(&e.sim, 0xffffff00u);
	T_EQ_U32(imu_core_time_now(&core, &t), 0);
	T_EQ_U32(t, 0xffffff00u);
	e.fail_at = e.nxfer;
	T_EQ_U32(imu_core_time_now(&core, &t), EIO);
}

/*
 * The first samples after turn-on are not good (DS Table 4, AN5296 Table
 * 45): the settle ends the core reports match the chip's own settling.
 */
static void
test_settle_ends(void)
{
	struct imu_config c = dflt();
	struct asm330lhh_sim *s;
	uint8_t b[6];
	uint32_t ts0;

	fresh();
	s = &e.sim;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	ts0 = s->ts;
	T_EQ_U32(core.xl_settle_end, ts0 + 1400);
	T_EQ_U32(core.g_settle_end, ts0 + 2800);
	T_ASSERT(core.on_host_ns == sim_now_ns(s));

	/* One sample before the end the output still reads as settling. */
	sim_advance_us(s,
	    (uint64_t)(core.xl_settle_end - s->ts - 400) * TICK_US);
	T_EQ_U32(sim_read(s, SIM_REG_OUTX_L_A, b, 6), 0);
	T_EQ_U32(b[0] | b[1] << 8, SIM_SETTLING_RAW);
	sim_advance_us(s, 800 * TICK_US);
	T_EQ_U32(sim_read(s, SIM_REG_OUTX_L_A, b, 6), 0);
	T_ASSERT((b[0] | b[1] << 8) != SIM_SETTLING_RAW);
	/* The gyroscope needs longer. */
	T_EQ_U32(sim_read(s, SIM_REG_OUTX_L_G, b, 6), 0);
	T_EQ_U32(b[0] | b[1] << 8, SIM_SETTLING_RAW);
	sim_advance_us(s,
	    (uint64_t)(core.g_settle_end - s->ts + 400) * TICK_US);
	T_EQ_U32(sim_read(s, SIM_REG_OUTX_L_G, b, 6), 0);
	T_ASSERT((b[0] | b[1] << 8) != SIM_SETTLING_RAW);
}

/*
 * If the watermark flag is already up when everything runs, the edge came
 * before the driver looked: drain now.
 */
static void
test_catch_up(void)
{
	struct imu_config c;

	/* 416 Hz, watermark 1, and slow transfers: words wait at the end. */
	fresh();
	c = config(416000, 4, 500, 1, 0, 1);
	e.xfer_us = 3000;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	T_EQ_U32(e.drain_calls, 1);
	T_ASSERT(e.drain_level >= 1);

	/* With nothing waiting there is no drain. */
	fresh();
	c = dflt();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	T_EQ_U32(e.drain_calls, 0);
	no_rules("catch up");
}

/* After a power loss the chip is back at its reset values. */
static void
test_reinit_after_power_cycle(void)
{
	struct imu_config c = dflt();
	struct asm330lhh_sim *s;
	bool match;

	fresh();
	s = &e.sim;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_advance_us(s, 500000);
	T_ASSERT(s->ts > 0);

	/* While it boots, the check cannot read. */
	sim_fault_power_cycle(s);
	match = true;
	T_EQ_U32(imu_core_check(&core, &match), EIO);

	/* After the boot it answers, with reset values: a mismatch. */
	sim_advance_us(s, 20000);
	T_EQ_U32(imu_core_check(&core, &match), 0);
	T_ASSERT(!match);

	/* Start refuses to wait for it; re-init does. */
	sim_fault_power_cycle(s);
	e.nw = 0;
	T_EQ_U32(imu_core_start(&core, &c), EIO);
	T_EQ_U32(e.nw, 0);
	T_EQ_U32(imu_core_reinit(&core), 0);
	T_ASSERT(core.running);
	match = false;
	T_EQ_U32(imu_core_check(&core, &match), 0);
	T_ASSERT(match);
	T_EQ_U32(s->reg[SIM_REG_CTRL1_XL], 0x48);
	T_EQ_U32(s->reg[SIM_REG_INT2_CTRL], 0x08);
	T_EQ_U32(core.next_flags, IMU_REC_LOST | IMU_REC_RESTART);
	T_EQ_U32(core.bringups, 2);
	T_EQ_U32(s->ts, 0);
	no_rules("re-init");

	/* Re-init after a check that found a lost set-up, boot long over. */
	sim_fault_power_cycle(s);
	sim_advance_us(s, 20000);
	T_EQ_U32(imu_core_reinit(&core), 0);
	no_rules("re-init after boot");

	/* A plain start clears the flags a re-init left. */
	T_EQ_U32(imu_core_start(&core, &c), 0);
	T_EQ_U32(core.next_flags, 0);
}

/* A chip that stays silent is given 50 ms, no more. */
static void
test_reinit_gives_up(void)
{
	struct imu_config c = dflt();
	uint64_t t0;

	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_fault_mute(&e.sim, true);
	e.nxfer = 0;
	t0 = sim_now_ns(&e.sim);
	T_EQ_U32(imu_core_reinit(&core), EIO);
	T_EQ_U32(e.nxfer, 11);
	T_EQ_U32(e.nw, NBRINGUP);
	T_ASSERT(!core.running);
	T_ASSERT(sim_now_ns(&e.sim) - t0 >= 50000000ULL);
	T_ASSERT(sim_now_ns(&e.sim) - t0 < 60000000ULL);
}

/* The check notices each of the registers it covers. */
static void
test_check_mismatch(void)
{
	struct imu_config c = dflt();
	static const struct {
		uint8_t reg, val;
	} change[] = {
		{ SIM_REG_CTRL1_XL, 0x44 },  /* another full scale */
		{ SIM_REG_CTRL2_G, 0x48 },   /* another full scale */
		{ SIM_REG_CTRL3_C, 0x04 },   /* BDU off */
		{ SIM_REG_INT2_CTRL, 0x00 }, /* INT2 not routed */
	};
	uint8_t v;
	bool match;
	size_t i;

	for (i = 0; i < sizeof(change) / sizeof(change[0]); i++) {
		fresh();
		T_EQ_U32(imu_core_start(&core, &c), 0);
		v = change[i].val;
		T_EQ_U32(sim_write(&e.sim, change[i].reg, &v, 1), 0);
		match = true;
		T_EQ_U32(imu_core_check(&core, &match), 0);
		if (!T_ASSERT(!match))
			t_diag("register %02x", change[i].reg);
	}

	/* A failed read is an error, not a mismatch. */
	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	for (i = 0; i < 2; i++) {
		e.fail_at = e.nxfer + i;
		match = true;
		T_EQ_U32(imu_core_check(&core, &match), EIO);
	}
}

/* The ODR, FS and batch codes of the datasheet for each value. */
static const struct {
	uint32_t mhz;
	uint8_t code;
} odrs[] = {
	{ 12500, 1 },
	{ 26000, 2 },
	{ 52000, 3 },
	{ 104000, 4 },
	{ 208000, 5 },
	{ 416000, 6 },
};
static const struct {
	uint32_t range;
	uint8_t code;
} afs[] = { { 2, 0 }, { 4, 2 }, { 8, 3 }, { 16, 1 } };
static const struct {
	uint32_t range;
	uint8_t code;
} gfs[] = { { 125, 2 }, { 250, 0 }, { 500, 4 }, { 1000, 8 }, { 2000, 12 },
	{ 4000, 1 } };
static const struct {
	uint32_t mhz;
	uint8_t code;
} temps[] = { { 0, 0 }, { 1600, 1 }, { 12500, 2 }, { 52000, 3 } };
static const struct {
	uint32_t slots;
	uint8_t code;
} decs[] = { { 1, 1 }, { 8, 2 }, { 32, 3 } };
static const uint32_t wms[] = { 1, 30, 255, 256, 511 };

#define NELEM(a) (sizeof(a) / sizeof((a)[0]))

/* Every allowed ODR and full scale, and the registers that result. */
static void
test_reconfig_all(void)
{
	struct imu_config c = dflt();
	struct asm330lhh_sim *s;
	uint32_t wm, ts_before;
	size_t i, j, k, n, t, d;
	bool match;
	uint8_t want4;

	fresh();
	s = &e.sim;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	n = 0;
	for (i = 0; i < NELEM(odrs); i++)
		for (j = 0; j < NELEM(afs); j++)
			for (k = 0; k < NELEM(gfs); k++, n++) {
				t = 1 +
				    n % 2; /* 1.6 Hz or 12.5 Hz: ODR >= 12.5 */
				d = n % NELEM(decs);
				wm = wms[n % NELEM(wms)];
				c = config(odrs[i].mhz, afs[j].range,
				    gfs[k].range, wm, temps[t].mhz,
				    decs[d].slots);
				sim_advance_us(s, 50000);
				ts_before = s->ts;
				T_EQ_U32(imu_core_reconfig(&core, &c), 0);
				if (!T_EQ_U32(s->reg[SIM_REG_CTRL1_XL],
					odrs[i].code << 4 | afs[j].code << 2) ||
				    !T_EQ_U32(s->reg[SIM_REG_CTRL2_G],
					odrs[i].code << 4 | gfs[k].code) ||
				    !T_EQ_U32(s->reg[SIM_REG_FIFO_CTRL3],
					odrs[i].code << 4 | odrs[i].code)) {
					t_diag("odr %u fs %u/%u", odrs[i].mhz,
					    afs[j].range, gfs[k].range);
					return;
				}
				want4 = decs[d].code << 6 | temps[t].code << 4 |
				    6;
				T_EQ_U32(s->reg[SIM_REG_FIFO_CTRL4], want4);
				T_EQ_U32(s->reg[SIM_REG_FIFO_CTRL1], wm & 0xff);
				T_EQ_U32(s->reg[SIM_REG_FIFO_CTRL2], wm >> 8);
				T_EQ_U32(s->reg[SIM_REG_INT2_CTRL], 0x08);
				T_EQ_U32(s->reg[SIM_REG_CTRL9_XL], 0xe2);
				/* The counter was not reset. */
				T_EQ_U32(s->ts, ts_before);
				match = false;
				T_EQ_U32(imu_core_check(&core, &match), 0);
				T_ASSERT(match);
				T_EQ_U32(core.next_flags, IMU_REC_CONFIG);
				/* Settled 35 and 70 ms after the sensors came
				 * on. */
				T_EQ_U32(core.xl_settle_end, ts_before + 1400);
				T_EQ_U32(core.g_settle_end, ts_before + 2800);
				T_EQ_U32(core.cur.cfg.odr_mhz, c.odr_mhz);
				core.next_flags = 0;
			}
	T_EQ_U32(core.bringups, 1);
	no_rules("reconfig");
	T_EQ_U32(s->cnt.boots, 1);
	T_EQ_U32(s->cnt.sw_resets, 1);
}

/* Reconfiguration: sensors off first, FIFO delivered, then bypass. */
static void
test_reconfig_order(void)
{
	struct imu_config c = dflt();
	struct asm330lhh_sim *s;
	size_t first;

	fresh();
	s = &e.sim;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_advance_us(s, 400000);
	T_ASSERT(sim_fifo_level(s) > 30);
	e.nw = 0;
	c = config(208000, 8, 1000, 60, 12500, 8);
	e.xfer_us = 100;
	T_EQ_U32(imu_core_reconfig(&core, &c), 0);

	/* The drain saw both sensors off and the old words still there. */
	T_EQ_U32(e.drain_calls, 1);
	T_EQ_U32(e.drain_ctrl1, 0);
	T_EQ_U32(e.drain_ctrl2, 0);
	T_ASSERT(e.drain_level > 30);

	/* Gyroscope off, accelerometer off, then the new set-up. */
	T_EQ_U32(e.w[0].reg, SIM_REG_CTRL2_G);
	T_EQ_U32(e.w[0].data[0], 0);
	T_EQ_U32(e.w[1].reg, SIM_REG_CTRL1_XL);
	T_EQ_U32(e.w[1].data[0], 0);
	first = 2;
	T_EQ_U32(e.w[first].reg, SIM_REG_FIFO_CTRL4);
	/* Bypass mode (mode bits 0) clears the FIFO. */
	T_EQ_U32(e.w[first].data[0] & 7, 0);
	/* 2 power-down, 8 FIFO set-up, 4 full scales and rates. */
	T_EQ_U32(e.nw, 2 + 8 + 4);
	/* No reboot, reset or route change. */
	T_EQ_U32(e.sim.cnt.boots, 1);
	T_EQ_U32(e.sim.cnt.sw_resets, 1);
	T_ASSERT(e.sim.xl_on_osc < e.sim.g_on_osc);
	no_rules("reconfig order");

	/* A later re-init brings back the new set-up, not the old one. */
	sim_fault_power_cycle(s);
	sim_advance_us(s, 20000);
	T_EQ_U32(imu_core_reinit(&core), 0);
	T_EQ_U32(s->reg[SIM_REG_CTRL1_XL], 0x5c); /* 208 Hz, +-8 g */
	T_EQ_U32(s->reg[SIM_REG_CTRL2_G], 0x58);  /* 208 Hz, +-1000 dps */
	T_EQ_U32(s->reg[SIM_REG_FIFO_CTRL1], 60);
	no_rules("re-init after reconfig");
}

/* A transfer that fails during a reconfiguration leaves the sensors off. */
static void
test_reconfig_nack(void)
{
	struct imu_config c = dflt();
	struct imu_config n = config(416000, 8, 2000, 100, 0, 8);
	uint32_t total, k, base;
	bool match;

	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	base = e.nxfer;
	T_EQ_U32(imu_core_reconfig(&core, &n), 0);
	total = e.nxfer - base;
	T_ASSERT(total > 15);

	for (k = 0; k < total; k++) {
		fresh();
		T_EQ_U32(imu_core_start(&core, &c), 0);
		e.fail_at = e.nxfer + k;
		if (!T_EQ_U32(imu_core_reconfig(&core, &n), EIO)) {
			t_diag("failing transfer %u", k);
			continue;
		}
		T_ASSERT(!core.running);
		no_rules("failed reconfig");
		/* The old set-up is what a re-init brings back. */
		sim_advance_us(&e.sim, 1000000);
		T_EQ_U32(imu_core_reinit(&core), 0);
		match = false;
		T_EQ_U32(imu_core_check(&core, &match), 0);
		T_ASSERT(match);
		/*
		 * Brought back with the set-up the core holds: the old one,
		 * unless only the last read failed, after the new one stood.
		 */
		T_EQ_U32(e.sim.reg[SIM_REG_CTRL1_XL], core.exp_ctrl[0]);
		no_rules("re-init after failed reconfig");
	}
}

static void
test_stop(void)
{
	struct imu_config c = dflt();
	struct asm330lhh_sim *s;
	uint32_t total, k, base;

	fresh();
	s = &e.sim;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	base = e.nxfer;
	e.nw = 0;
	T_EQ_U32(imu_core_stop(&core), 0);
	total = e.nxfer - base;
	T_ASSERT(!core.running);
	T_EQ_U32(s->reg[SIM_REG_INT2_CTRL], 0);
	T_EQ_U32(s->reg[SIM_REG_INT_CFG1], 0);
	T_EQ_U32(s->reg[SIM_REG_CTRL1_XL], 0);
	T_EQ_U32(s->reg[SIM_REG_CTRL2_G], 0);
	T_EQ_U32(s->reg[SIM_REG_FIFO_CTRL4] & 7, 0);
	T_EQ_U32(e.disarm_calls, 1);
	T_EQ_U32(sim_fifo_level(s), 0);
	T_ASSERT(!sim_int2_level(s));
	/* INT2 off first, then gyroscope and accelerometer. */
	T_EQ_U32(e.w[0].reg, SIM_REG_INT2_CTRL);
	T_EQ_U32(e.w[e.nw - 3].reg, SIM_REG_CTRL2_G);
	T_EQ_U32(e.w[e.nw - 2].reg, SIM_REG_CTRL1_XL);
	no_rules("stop");

	/* An error does not stop the rest; the first one is returned. */
	for (k = 0; k < total; k++) {
		fresh();
		T_EQ_U32(imu_core_start(&core, &c), 0);
		e.fail_at = e.nxfer + k;
		if (!T_EQ_U32(imu_core_stop(&core), EIO))
			continue;
		/* Every step but the one that failed was still done. */
		if (!(e.fail_write && e.fail_reg == SIM_REG_CTRL1_XL))
			T_EQ_U32(e.sim.reg[SIM_REG_CTRL1_XL], 0);
		if (!(e.fail_write && e.fail_reg == SIM_REG_CTRL2_G))
			T_EQ_U32(e.sim.reg[SIM_REG_CTRL2_G], 0);
		if (e.fail_reg != SIM_REG_FIFO_CTRL4)
			T_EQ_U32(e.sim.reg[SIM_REG_FIFO_CTRL4] & 7, 0);
		T_EQ_U32(e.disarm_calls, 1);
		T_ASSERT(!core.running);
		no_rules("stop with error");
	}

	/* Failing the very first transfer: the error is EIO. */
	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	e.fail_at = e.nxfer;
	T_EQ_U32(imu_core_stop(&core), EIO);
	T_EQ_U32(e.sim.reg[SIM_REG_CTRL1_XL], 0);
	T_EQ_U32(e.sim.reg[SIM_REG_FIFO_CTRL4] & 7, 0);

	/* Two failures with different errors: the first one is returned. */
	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	e.fail_at = e.nxfer;
	e.fail_n = 2;
	e.distinct = true;
	T_EQ_U32(imu_core_stop(&core), EBUSY);
	T_EQ_U32(e.nfail, 2);
}

/*
 * The writes of the two self-test runs, from AN5296 Figures 25 and 26:
 * the sensor under test is the last thing turned on, and self-test and
 * sensor are switched off at the end.
 */
static const struct wrec selftest_writes[] = {
	{ 0x11, 1, { 0x00 } }, /* gyroscope off */
	{ 0x10, 1, { 0x00 } }, /* accelerometer off */
	{ 0x09, 1, { 0x00 } }, /* FIFO_CTRL3: no batching */
	{ 0x0a, 1, { 0x00 } }, /* FIFO_CTRL4: bypass */
	/* Gyroscope run, Figure 26. */
	{ 0x18, 1, { 0x02 } }, /* CTRL9_XL */
	{ 0x12, 1, { 0x44 } }, /* CTRL3_C */
	/* CTRL4_C, CTRL5_C, CTRL6_C, CTRL7_G, CTRL8_XL in one write. */
	{ 0x13, 5, { 0x00, 0x00, 0x00, 0x00, 0x00 } },
	{ 0x19, 1, { 0x00 } }, /* CTRL10_C */
	{ 0x10, 1, { 0x00 } }, /* accelerometer off */
	{ 0x11, 1, { 0x5c } }, /* 208 Hz, +-2000 dps */
	{ 0x14, 1, { 0x04 } }, /* gyroscope self-test */
	{ 0x14, 1, { 0x00 } }, /* self-test off */
	{ 0x11, 1, { 0x00 } }, /* gyroscope off */
	/* Accelerometer run, Figure 25. */
	{ 0x18, 1, { 0x02 } },
	{ 0x12, 1, { 0x44 } },
	{ 0x13, 5, { 0x00, 0x00, 0x00, 0x00, 0x00 } },
	{ 0x19, 1, { 0x00 } },
	{ 0x11, 1, { 0x00 } }, /* gyroscope off */
	{ 0x10, 1, { 0x38 } }, /* 52 Hz, +-4 g */
	{ 0x14, 1, { 0x01 } }, /* accelerometer self-test */
	{ 0x14, 1, { 0x00 } },
	{ 0x10, 1, { 0x00 } },
};

static void
check_near(int32_t got, int32_t want, int32_t tol, const char *what)
{
	int32_t d = got > want ? got - want : want - got;

	if (!T_ASSERT(d <= tol))
		t_diag("%s: got %d, want %d", what, (int)got, (int)want);
}

static void
test_selftest_pass(void)
{
	struct imu_config c = dflt();
	struct imu_selftest r;
	struct asm330lhh_sim *s;
	int32_t a[3] = { 100000, -200000, 1000000 };
	int32_t g[3] = { 5000, -7000, 12000 };
	struct wrec again[NBRINGUP];
	size_t nsw, k;
	bool match;

	fresh();
	s = &e.sim;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_advance_us(s, 100000);
	/* The device is held still but not level: the offset cancels out. */
	sim_set_motion(s, a, g);
	e.nw = 0;
	memset(e.reads, 0, sizeof(e.reads));
	T_EQ_U32(imu_core_selftest(&core, &r), 0);

	/*
	 * Per sensor: 100 ms after turn-on and after self-test on, and one
	 * sample discarded before each five that are averaged.
	 */
	T_EQ_U32(e.sensor_on_waits, 2);
	T_EQ_U32(e.st_on_waits, 2);
	T_EQ_U32(e.reads[SIM_REG_OUTX_L_G], 2 * (1 + 5));
	T_EQ_U32(e.reads[SIM_REG_OUTX_L_A], 2 * (1 + 5));

	nsw = sizeof(selftest_writes) / sizeof(selftest_writes[0]);
	T_EQ_U32(e.nw, nsw + NBRINGUP);
	writes_are(0, selftest_writes, nsw);
	/*
	 * Then the whole bring-up again. It starts from the registers the
	 * tests left, so the two CTRL3_C writes keep BDU: BOOT and
	 * SW_RESET on top of 0x44.
	 */
	memcpy(again, bringup_writes, sizeof(again));
	again[2].data[0] = 0xc4;
	again[3].data[0] = 0x45;
	writes_are(nsw, again, NBRINGUP);

	T_EQ_U32(r.size, sizeof(r));
	T_EQ_U32(r.accel.result, IMU_SELFTEST_PASS);
	T_EQ_U32(r.gyro.result, IMU_SELFTEST_PASS);
	T_EQ_U32(r.accel.error, 0);
	T_EQ_U32(r.gyro.error, 0);
	for (k = 0; k < 3; k++) {
		/* 500 mg and 300 dps on each axis, to within one LSB. */
		check_near(r.accel.delta[k], SIM_ST_ACCEL_UG, 130, "accel");
		check_near(r.gyro.delta[k], SIM_ST_GYRO_MDPS, 100, "gyro");
	}

	/* Back to streaming with the old set-up. */
	T_ASSERT(core.running);
	match = false;
	T_EQ_U32(imu_core_check(&core, &match), 0);
	T_ASSERT(match);
	T_EQ_U32(core.next_flags, IMU_REC_CONFIG | IMU_REC_LOST);
	T_EQ_U32(s->reg[SIM_REG_CTRL5_C], 0);
	T_EQ_U32(e.drain_calls, 1);
	T_EQ_U32(core.bringups, 2);
	no_rules("selftest");
}

static void
selftest_with(int32_t accel_ug, int32_t gyro_mdps, uint32_t want_accel,
    uint32_t want_gyro)
{
	struct imu_config c = dflt();
	struct imu_selftest r;

	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_set_selftest_delta(&e.sim, accel_ug, gyro_mdps);
	T_EQ_U32(imu_core_selftest(&core, &r), 0);
	if (!T_EQ_U32(r.accel.result, want_accel) ||
	    !T_EQ_U32(r.gyro.result, want_gyro))
		t_diag("accel %d ug, gyro %d mdps", (int)accel_ug,
		    (int)gyro_mdps);
	no_rules("selftest limits");
	T_ASSERT(core.running);
}

/* DS Table 3: 40..1700 mg, and 150..700 dps at +-2000 dps. */
static void
test_selftest_limits(void)
{
	/* Both well inside, both well below, both well above. */
	selftest_with(500000, 300000, IMU_SELFTEST_PASS, IMU_SELFTEST_PASS);
	selftest_with(30000, 10000, IMU_SELFTEST_FAIL, IMU_SELFTEST_FAIL);
	selftest_with(2000000, 900000, IMU_SELFTEST_FAIL, IMU_SELFTEST_FAIL);
	/* Each sensor on its own. */
	selftest_with(500000, 10000, IMU_SELFTEST_PASS, IMU_SELFTEST_FAIL);
	selftest_with(30000, 300000, IMU_SELFTEST_FAIL, IMU_SELFTEST_PASS);
	selftest_with(2000000, 300000, IMU_SELFTEST_FAIL, IMU_SELFTEST_PASS);
	selftest_with(500000, 900000, IMU_SELFTEST_PASS, IMU_SELFTEST_FAIL);
	/* Just either side of each limit. */
	selftest_with(39000, 149000, IMU_SELFTEST_FAIL, IMU_SELFTEST_FAIL);
	selftest_with(41000, 151000, IMU_SELFTEST_PASS, IMU_SELFTEST_PASS);
	selftest_with(1699000, 699000, IMU_SELFTEST_PASS, IMU_SELFTEST_PASS);
	selftest_with(1701000, 701000, IMU_SELFTEST_FAIL, IMU_SELFTEST_FAIL);
}

/* The result of a failed test still says what was measured. */
static void
test_selftest_fail_values(void)
{
	struct imu_config c = dflt();
	struct imu_selftest r;
	size_t k;

	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_set_selftest_delta(&e.sim, 2000000, 900000);
	T_EQ_U32(imu_core_selftest(&core, &r), 0);
	for (k = 0; k < 3; k++) {
		check_near(r.accel.delta[k], 2000000, 130, "accel");
		check_near(r.gyro.delta[k], 900000, 100, "gyro");
	}

	/* The limits are on the size of the change, whatever its sign. */
	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_set_selftest_delta(&e.sim, -500000, -300000);
	T_EQ_U32(imu_core_selftest(&core, &r), 0);
	T_EQ_U32(r.accel.result, IMU_SELFTEST_PASS);
	T_EQ_U32(r.gyro.result, IMU_SELFTEST_PASS);
	for (k = 0; k < 3; k++) {
		check_near(r.accel.delta[k], 500000, 130, "accel");
		check_near(r.gyro.delta[k], 300000, 100, "gyro");
	}
}

/*
 * The change is the mean of five samples times the sensitivity, rounded to
 * the nearest micro-g, whatever its sign. At +-4 g (122 ug/LSB) the
 * simulator gives 4098 LSB for 500 mg. One LSB more (or less) on the last
 * four of the five samples makes the mean 4098.8 LSB, 500053.6 ug: 500054
 * when rounded, 500053 when cut off.
 */
static void
test_selftest_rounding(void)
{
	static const int32_t sign[2] = { 1, -1 };
	static const int32_t zero[3] = { 0, 0, 0 };
	struct imu_config c = dflt();
	struct imu_selftest r;
	size_t i, k;

	for (i = 0; i < 2; i++) {
		fresh();
		/* No gravity, so every axis starts from 0 LSB. */
		sim_set_motion(&e.sim, zero, zero);
		T_EQ_U32(imu_core_start(&core, &c), 0);
		sim_set_selftest_delta(&e.sim, sign[i] * SIM_ST_ACCEL_UG,
		    SIM_ST_GYRO_MDPS);
		/* Read 1 is discarded, read 2 is the first one added up. */
		e.bump_after = 2;
		e.bump_ug = sign[i] * 122;
		T_EQ_U32(imu_core_selftest(&core, &r), 0);
		T_EQ_U32(e.st_xl_reads, 1 + 5);
		T_EQ_U32(r.accel.result, IMU_SELFTEST_PASS);
		for (k = 0; k < 3; k++)
			if (!T_EQ_I64(r.accel.delta[k], 500054))
				t_diag("sign %d, axis %zu", (int)sign[i], k);
		no_rules("selftest rounding");
	}
}

/*
 * A transfer that fails anywhere in the self-test makes the call fail
 * with that error and marks the sensor being tested; the chip can be
 * brought back with a re-init either way.
 */
static void
test_selftest_nack(void)
{
	struct imu_config c = dflt();
	struct imu_selftest r;
	uint32_t total, k, base;
	bool gyro_err, accel_err, match;

	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	base = e.nxfer;
	T_EQ_U32(imu_core_selftest(&core, &r), 0);
	total = e.nxfer - base;
	T_ASSERT(total > 60);

	gyro_err = accel_err = false;
	for (k = 0; k < total; k++) {
		fresh();
		T_EQ_U32(imu_core_start(&core, &c), 0);
		e.fail_at = e.nxfer + k;
		if (!T_EQ_U32(imu_core_selftest(&core, &r), EIO)) {
			t_diag("failing transfer %u", k);
			continue;
		}
		if (r.gyro.result == IMU_SELFTEST_ERROR) {
			gyro_err = true;
			T_EQ_U32(r.gyro.error, EIO);
		}
		if (r.accel.result == IMU_SELFTEST_ERROR) {
			accel_err = true;
			T_EQ_U32(r.accel.error, EIO);
		}
		no_rules("failed self-test");
		sim_advance_us(&e.sim, 1000000);
		T_EQ_U32(imu_core_reinit(&core), 0);
		match = false;
		T_EQ_U32(imu_core_check(&core, &match), 0);
		T_ASSERT(match);
		no_rules("re-init after failed self-test");
	}
	T_ASSERT(gyro_err);
	T_ASSERT(accel_err);
}

/* A sensor whose data never comes is a timeout, not a hang. */
static void
test_selftest_no_data(void)
{
	struct imu_config c = dflt();
	struct imu_selftest r;

	fresh();
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_fault_freeze(&e.sim, true);
	T_EQ_U32(imu_core_selftest(&core, &r), ETIMEDOUT);
	T_EQ_U32(r.gyro.result, IMU_SELFTEST_ERROR);
	T_EQ_U32(r.gyro.error, ETIMEDOUT);
	T_EQ_U32(r.accel.result, IMU_SELFTEST_ERROR);
	T_EQ_U32(r.accel.error, ETIMEDOUT);
	/* The chip was still brought back. */
	T_ASSERT(core.running);
	no_rules("self-test without data");
}

/*
 * The FIFO path: drains against the running simulator, as the chip
 * thread will run them.
 */

#define SLOT_TICKS_104	384	   /* 104 Hz: 6 ticks x ODR coefficient 64 */
#define TEMP_TICKS_1HZ6 (6 * 4096) /* the simulator's 1.6 Hz */
#define WORDS_PER_SLOT	3	   /* timestamp, gyroscope, accelerometer */

/*
 * Runs the chip for ms milliseconds in 1 ms steps and drains after each
 * new rising edge on INT2, as the chip thread does on a pulse. After every
 * drain the line must be low, or no edge would ever come again.
 */
static void
run_ms(uint32_t ms)
{
	uint32_t edges, i;

	edges = e.sim.cnt.int2_edges;
	for (i = 0; i < ms; i++) {
		sim_advance_us(&e.sim, 1000);
		if (e.sim.cnt.int2_edges == edges)
			continue;
		edges = e.sim.cnt.int2_edges;
		T_EQ_U32(drain_all(), 0);
		/* The drain read whole slots: nothing waits for the next one.
		 */
		T_EQ_U32(core.fifo.nheld, 0);
		if (!T_ASSERT(!sim_int2_level(&e.sim))) {
			t_diag("INT2 high after a drain, %zu words",
			    sim_fifo_level(&e.sim));
			return;
		}
	}
}

static bool
settling_raw(const struct imu_record *r)
{
	if (r->kind == IMU_REC_TEMP)
		return (r->raw[0] == SIM_SETTLING_RAW);
	return (r->raw[0] == SIM_SETTLING_RAW &&
	    r->raw[1] == SIM_SETTLING_RAW && r->raw[2] == SIM_SETTLING_RAW);
}

/*
 * Checks records [from, to): times strictly up per kind, starting after
 * the times in last[] (0: none yet), which it updates; counts each kind
 * in n[].
 */
static void
times_up(size_t from, size_t to, uint64_t last[4], size_t n[4])
{
	const struct imu_record *r;
	size_t i;

	for (i = from; i < to; i++) {
		r = &e.rec[i];
		if (!T_ASSERT(
			r->kind >= IMU_REC_ACCEL && r->kind <= IMU_REC_TEMP))
			continue;
		if (last[r->kind] != 0 && !T_ASSERT(r->t_ns > last[r->kind]))
			t_diag("record %zu, kind %u", i, r->kind);
		last[r->kind] = r->t_ns;
		n[r->kind]++;
	}
}

/*
 * Two seconds of the default set-up. Every sample comes out once, timed
 * by its own slot's timestamp word, on the simulator's slot grid; the
 * settling flag is on exactly the samples the simulator gave while the
 * sensor settled.
 */
static void
stream(bool ts_last)
{
	struct imu_config c = dflt();
	const struct imu_record *r;
	uint64_t last[4] = { 0 }, on, end, slots, temps, ticks;
	size_t n[4] = { 0 }, i;

	fresh();
	sim_set_ts_last(&e.sim, ts_last);
	e.real_drain = true;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	on = core.on_ticks;
	run_ms(2000);
	/* And the words still below the watermark. */
	T_EQ_U32(drain_all(), 0);
	T_EQ_U32(sim_fifo_level(&e.sim), 0);
	end = e.sim.ts;

	times_up(0, e.nrec, last, n);
	memset(last, 0, sizeof(last));
	for (i = 0; i < e.nrec; i++) {
		r = &e.rec[i];
		ticks = r->t_ns / TICK_US / 1000;
		if (!T_EQ_U64(r->t_ns % (TICK_US * 1000), 0) ||
		    !T_ASSERT(ticks > on && ticks <= end))
			t_diag("record %zu", i);
		if (r->kind == IMU_REC_TEMP) {
			if (!T_EQ_U32(r->flags,
				settling_raw(r) ? IMU_REC_SETTLING : 0))
				t_diag("record %zu", i);
			continue;
		}
		/* Each slot exactly one sample period after the last. */
		if (last[r->kind] != 0 &&
		    !T_EQ_U64(r->t_ns - last[r->kind],
			SLOT_TICKS_104 * TICK_US * 1000))
			t_diag("record %zu", i);
		if (last[r->kind] == 0)
			T_ASSERT(ticks - on <= SLOT_TICKS_104);
		last[r->kind] = r->t_ns;
		if (!T_EQ_U32(r->flags, settling_raw(r) ? IMU_REC_SETTLING : 0))
			t_diag("record %zu", i);
	}
	/* Settling samples did come, and so did settled ones. */
	T_ASSERT(e.nrec > 0 && settling_raw(&e.rec[0]));
	T_ASSERT(e.rec[e.nrec - 1].flags == 0);

	slots = (end - on) / SLOT_TICKS_104;
	if (!T_ASSERT(
		n[IMU_REC_GYRO] + 1 >= slots && n[IMU_REC_GYRO] <= slots + 1))
		t_diag("%zu gyro records, %u slots", n[IMU_REC_GYRO],
		    (unsigned)slots);
	T_EQ_U32(n[IMU_REC_ACCEL], n[IMU_REC_GYRO]);
	temps = (end - on) / TEMP_TICKS_1HZ6;
	if (!T_ASSERT(
		n[IMU_REC_TEMP] + 1 >= temps && n[IMU_REC_TEMP] <= temps + 1))
		t_diag("%zu temperature records", n[IMU_REC_TEMP]);

	/* Level, at rest: about 1 g on Z, 0 elsewhere (+-4 g, 122 ug/LSB). */
	r = &e.rec[e.nrec - 1];
	for (i = e.nrec; i-- > 0;)
		if (e.rec[i].kind == IMU_REC_ACCEL) {
			r = &e.rec[i];
			break;
		}
	check_near(r->v[2], 1000000, 122, "accel z");
	check_near(r->v[0], 0, 122, "accel x");

	T_ASSERT(e.max_data_len > 0 &&
	    e.max_data_len <= IMU_BURST_DEFAULT * IMU_FIFO_WORD_LEN);
	T_EQ_U32(core.stats.words, e.sim.cnt.words_out);
	T_EQ_U32(core.fifo.stats.bad_words, 0);
	T_EQ_U32(core.stats.overruns, 0);
	T_EQ_U32(e.sim.cnt.words_lost, 0);
	T_EQ_U32(e.drain_errors, 0);
	no_rules("stream");
}

static void
test_drain_stream(void)
{
	stream(false);
}

static void
test_drain_stream_ts_last(void)
{
	stream(true);
}

/*
 * INT2 never rises (a broken wire). The once-a-second check of the state
 * machine finds the watermark flag set and drains; nothing is lost.
 */
static void
test_drain_int_stuck(void)
{
	struct imu_config c = dflt();
	uint64_t last[4] = { 0 };
	size_t n[4] = { 0 }, i;
	uint32_t k, bursts;

	fresh();
	e.real_drain = true;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_fault_int_stuck(&e.sim, true);
	for (k = 0; k < 4; k++) {
		sim_advance_us(&e.sim, 1000000);
		bursts = core.stats.bursts;
		T_EQ_U32(drain_all(), 0);
		T_ASSERT(core.stats.bursts > bursts);
		T_ASSERT(sim_fifo_level(&e.sim) < c.watermark);
	}
	T_EQ_U32(e.sim.cnt.int2_edges, 0);
	T_ASSERT(e.mores > 0);
	T_EQ_U32(e.sim.cnt.words_lost, 0);
	T_EQ_U32(core.stats.overruns, 0);
	times_up(0, e.nrec, last, n);
	for (i = 0; i < e.nrec; i++)
		T_EQ_U32(e.rec[i].flags & (IMU_REC_LOST | IMU_REC_T_EST), 0);
	/* About 104 samples a second of each kind. */
	T_ASSERT(n[IMU_REC_GYRO] > 400 && n[IMU_REC_GYRO] < 420);
	no_rules("stuck INT2");
}

/*
 * -B bounds each FIFO read; smaller bursts take more drain calls, and the
 * records are the same whatever the size.
 */
static void
test_drain_burst(void)
{
	static const uint32_t bursts[] = { 1, 4, 32, 512 };
	struct imu_config c = dflt();
	size_t i, nrec0 = 0;

	for (i = 0; i < T_NCASES(bursts); i++) {
		fresh();
		e.real_drain = true;
		T_EQ_U32(imu_core_set_burst(&core, bursts[i]), 0);
		T_EQ_U32(imu_core_start(&core, &c), 0);
		run_ms(1000);
		T_EQ_U32(drain_all(), 0);
		if (!T_ASSERT(e.max_data_len <= bursts[i] * IMU_FIFO_WORD_LEN))
			t_diag("burst %u", (unsigned)bursts[i]);
		if (bursts[i] < c.watermark) {
			T_EQ_U32(e.max_data_len, bursts[i] * IMU_FIFO_WORD_LEN);
			/* Four bursts are less than a watermark's worth. */
			if (bursts[i] * 4 < c.watermark)
				T_ASSERT(e.mores > 0);
		}
		if (i == 0)
			nrec0 = e.nrec;
		if (!T_EQ_U32(e.nrec, nrec0))
			t_diag("burst %u", (unsigned)bursts[i]);
		no_rules("burst");
	}
	T_EQ_U32(imu_core_set_burst(&core, 0), EINVAL);
	T_EQ_U32(imu_core_set_burst(&core, IMU_BURST_MAX + 1), EINVAL);
	T_EQ_U32(core.burst, IMU_BURST_MAX);
	fresh();
	T_EQ_U32(core.burst, IMU_BURST_DEFAULT);
}

/*
 * One drain call does at most four bursts while the sensors run, hands
 * on what it decoded, and asks to be called again.
 */
static void
test_drain_rounds(void)
{
	struct imu_config c = dflt();
	uint32_t bursts;
	bool more;

	fresh();
	e.real_drain = true;
	T_EQ_U32(imu_core_set_burst(&core, 4), 0);
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_advance_us(&e.sim, 500000);
	bursts = core.stats.bursts;
	T_EQ_U32(imu_core_drain(&core, &more), 0);
	T_ASSERT(more);
	T_EQ_U32(core.stats.bursts - bursts, 4);
	T_ASSERT(e.nrec > 0);
	T_EQ_U32(e.nrec, core.fifo.stats.records);
	T_EQ_U32(drain_all(), 0);
	T_ASSERT(sim_fifo_level(&e.sim) < c.watermark);
	no_rules("drain rounds");
}

/*
 * A slow bus: words arrive while a burst is read, here one for every two
 * read. A drain must not stop after reading the words the first status
 * counted while the line has gone high again.
 */
static void
test_drain_slow_bus(void)
{
	struct imu_config c = config(104000, 4, 500, 6, 1600, 1);
	uint64_t last[4] = { 0 };
	size_t n[4] = { 0 }, i;

	fresh();
	e.real_drain = true;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_advance_us(&e.sim, 100000);
	T_ASSERT(sim_fifo_level(&e.sim) >= 2 * c.watermark &&
	    sim_fifo_level(&e.sim) <= IMU_BURST_DEFAULT);
	/* 7 bytes x 228 us: half the 3.2 ms the chip takes per word. */
	e.byte_us = 228;
	T_EQ_U32(drain_all(), 0);
	T_ASSERT(!sim_int2_level(&e.sim));
	T_ASSERT(sim_fifo_level(&e.sim) < c.watermark);
	run_ms(1000);
	T_EQ_U32(drain_all(), 0);
	times_up(0, e.nrec, last, n);
	for (i = 0; i < e.nrec; i++)
		T_EQ_U32(e.rec[i].flags & (IMU_REC_LOST | IMU_REC_T_EST), 0);
	T_EQ_U32(e.sim.cnt.words_lost, 0);
	no_rules("slow bus");
}

/*
 * One timestamp word every 8 slots, at 208 Hz: the slots between are
 * timed at the batch rate and flagged, and the estimates land on the
 * simulator's slot times exactly. Nothing waits for the next drain.
 */
static void
decimation(bool ts_last)
{
	struct imu_config c = config(208000, 4, 500, 30, 1600, 8);
	uint64_t last[4] = { 0 }, prev;
	size_t n[4] = { 0 }, i, ngyro, nest;

	fresh();
	sim_set_ts_last(&e.sim, ts_last);
	e.real_drain = true;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	run_ms(1000);
	T_EQ_U32(drain_all(), 0);
	times_up(0, e.nrec, last, n);
	prev = 0;
	ngyro = nest = 0;
	for (i = 0; i < e.nrec; i++) {
		if (e.rec[i].kind != IMU_REC_GYRO)
			continue;
		if (prev != 0 &&
		    !T_EQ_U64(e.rec[i].t_ns - prev,
			SLOT_TICKS_104 / 2 * TICK_US * 1000))
			t_diag("record %zu", i);
		prev = e.rec[i].t_ns;
		ngyro++;
		if ((e.rec[i].flags & IMU_REC_T_EST) != 0)
			nest++;
	}
	/* Seven slots in eight are estimated. */
	if (!T_ASSERT(ngyro > 190 && nest * 8 >= (ngyro - 8) * 7 &&
		nest * 8 <= (ngyro + 8) * 7))
		t_diag("%zu gyro records, %zu estimated", ngyro, nest);
	no_rules("decimation");
}

static void
test_drain_decimation(void)
{
	decimation(false);
	decimation(true);
}

/*
 * INTERNAL_FREQ_FINE +-10: the counter ticks 1.5 % faster or slower than
 * 25 us, and sensor time is corrected for it (AN5296 §6): 384 ticks are
 * 9458128.1 ns or 9746192.9 ns.
 */
static void
test_drain_freq_fine(void)
{
	static const struct {
		int8_t fine;
		uint64_t ns;
	} v[] = { { 10, 9458128 }, { -10, 9746192 } };
	struct imu_config c = dflt();
	uint64_t prev, d;
	size_t i, k;

	for (k = 0; k < T_NCASES(v); k++) {
		fresh();
		e.real_drain = true;
		sim_set_freq_fine(&e.sim, v[k].fine);
		T_EQ_U32(imu_core_start(&core, &c), 0);
		run_ms(500);
		T_EQ_U32(drain_all(), 0);
		prev = 0;
		for (i = 0; i < e.nrec; i++) {
			if (e.rec[i].kind != IMU_REC_GYRO)
				continue;
			d = e.rec[i].t_ns - prev;
			if (prev != 0 &&
			    !T_ASSERT(d == v[k].ns || d == v[k].ns + 1))
				t_diag("FREQ_FINE %d: %llu ns", v[k].fine,
				    (unsigned long long)d);
			prev = e.rec[i].t_ns;
		}
		T_ASSERT(e.nrec > 100);
	}
}

/*
 * Words the decoder still holds when a drain fails come out at the next
 * bring-up, timed by the run they belong to.
 */
static void
test_drain_held_at_reinit(void)
{
	struct imu_config c = config(104000, 4, 500, 10, 1600, 8);
	size_t held, n1, i;
	bool more;

	fresh();
	e.real_drain = true;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_advance_us(&e.sim, 100000);
	/* Status, burst, then the second status read fails. */
	e.fail_at = e.nxfer + 2;
	T_EQ_U32(imu_core_drain(&core, &more), EIO);
	e.fail_at = -1;
	held = core.fifo.nheld;
	T_ASSERT(held > 0);
	n1 = e.nrec;
	T_EQ_U32(imu_core_reinit(&core), 0);
	T_EQ_U32(e.nrec, n1 + held);
	for (i = n1; i < e.nrec; i++)
		T_EQ_U32(e.rec[i].flags, IMU_REC_T_EST);
	T_EQ_U32(core.fifo.nheld, 0);
}

/*
 * Nobody drains for three seconds and the FIFO overflows. The overrun is
 * counted once, the first record after the gap says so, and the words
 * after it are timed from the timestamp words that follow, not from the
 * last one before the gap.
 */
static void
overrun(bool ts_last)
{
	struct imu_config c = dflt();
	uint64_t last[4] = { 0 }, end, oldest;
	size_t n[4] = { 0 }, n0, i, lost;

	fresh();
	sim_set_ts_last(&e.sim, ts_last);
	e.real_drain = true;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	run_ms(500);
	T_EQ_U32(drain_all(), 0);
	n0 = e.nrec;
	sim_advance_us(&e.sim, 3000000);
	T_ASSERT(e.sim.cnt.words_lost > 0);
	end = e.sim.ts;
	if (ts_last) {
		uint8_t b;

		/*
		 * Someone read FIFO_STATUS2 first, which clears
		 * FIFO_OVR_LATCHED; FIFO_OVR_IA still shows the overrun.
		 */
		T_EQ_U32(sim_read(&e.sim, SIM_REG_FIFO_STATUS2, &b, 1), 0);
	}
	T_EQ_U32(drain_all(), 0);
	T_EQ_U32(core.stats.overruns, 1);
	run_ms(500);
	T_EQ_U32(drain_all(), 0);
	T_EQ_U32(core.stats.overruns, 1);

	times_up(0, e.nrec, last, n);
	lost = 0;
	for (i = 0; i < e.nrec; i++)
		if ((e.rec[i].flags & IMU_REC_LOST) != 0)
			lost++;
	T_EQ_U32(lost, 1);
	if (!T_ASSERT(e.nrec > n0))
		return;
	T_ASSERT((e.rec[n0].flags & IMU_REC_LOST) != 0);
	/* The full FIFO held the last 512 words, about 170 slots. */
	oldest = end - (SIM_FIFO_WORDS / WORDS_PER_SLOT + 1) * SLOT_TICKS_104;
	if (!T_ASSERT(e.rec[n0].t_ns / TICK_US / 1000 >= oldest &&
		e.rec[n0].t_ns / TICK_US / 1000 <= end))
		t_diag("first record after the gap at %llu ticks, end %llu",
		    (unsigned long long)(e.rec[n0].t_ns / TICK_US / 1000),
		    (unsigned long long)end);
	no_rules("overrun");
}

static void
test_drain_overrun(void)
{
	overrun(false);
	overrun(true);
}

/*
 * A power cycle and a re-init restart the chip's counter. Sensor time
 * goes on from the last record plus the time the chip was away.
 */
static void
test_drain_reinit(void)
{
	struct imu_config c = dflt();
	uint64_t last[4] = { 0 }, t0, gap;
	size_t n[4] = { 0 }, n0, i;

	fresh();
	e.real_drain = true;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	run_ms(1000);
	T_EQ_U32(drain_all(), 0);
	n0 = e.nrec;
	t0 = 0;
	for (i = 0; i < n0; i++)
		if (e.rec[i].t_ns > t0)
			t0 = e.rec[i].t_ns;
	sim_fault_power_cycle(&e.sim);
	sim_advance_us(&e.sim, 500000);
	T_EQ_U32(imu_core_reinit(&core), 0);
	run_ms(1000);
	T_EQ_U32(drain_all(), 0);

	times_up(0, e.nrec, last, n);
	if (!T_ASSERT(e.nrec > n0))
		return;
	T_EQ_U32(e.rec[n0].flags & ~IMU_REC_SETTLING,
	    IMU_REC_LOST | IMU_REC_RESTART);
	for (i = n0 + 1; i < e.nrec; i++)
		T_EQ_U32(e.rec[i].flags & (IMU_REC_LOST | IMU_REC_RESTART), 0);
	/* Half a second away, plus the bring-up and one slot. */
	gap = e.rec[n0].t_ns - t0;
	if (!T_ASSERT(gap >= 500000000ULL && gap < 700000000ULL))
		t_diag("gap %llu ns", (unsigned long long)gap);
	no_rules("re-init");
}

/*
 * A reconfiguration hands on the words of the old set-up first; then the
 * slots follow the new rate, with the flag on the first new record.
 */
static void
test_drain_reconfig(void)
{
	static const int32_t a[3] = { 0, 0, 1000000 };
	static const int32_t g[3] = { 100000, 0, 0 }; /* 100 dps */
	struct imu_config c = dflt(), c2;
	uint64_t last[4] = { 0 }, prev;
	size_t n[4] = { 0 }, i, cfg, ncfg, prev_i;

	fresh();
	e.real_drain = true;
	sim_set_motion(&e.sim, a, g);
	T_EQ_U32(imu_core_start(&core, &c), 0);
	run_ms(1000);
	c2 = config(208000, 8, 1000, 60, 12500, 1);
	T_EQ_U32(imu_core_reconfig(&core, &c2), 0);
	/* The old set-up's words were all read before the FIFO was reset. */
	T_EQ_U32(e.sim.cnt.words_out, e.sim.cnt.words_in);
	run_ms(1000);
	T_EQ_U32(drain_all(), 0);

	/* The counter went on: the time base did not move. */
	T_EQ_I64(core.fifo.ns_base, 0);
	times_up(0, e.nrec, last, n);
	for (i = 0; i < e.nrec; i++)
		if (!T_ASSERT(e.rec[i].t_ns / TICK_US / 1000 <= e.sim.ts))
			t_diag("record %zu", i);
	cfg = e.nrec;
	ncfg = 0;
	for (i = 0; i < e.nrec; i++)
		if ((e.rec[i].flags & IMU_REC_CONFIG) != 0) {
			if (ncfg++ == 0)
				cfg = i;
		}
	T_EQ_U32(ncfg, 1);
	if (!T_ASSERT(cfg > 0 && cfg + 10 < e.nrec))
		return;
	/* Gyroscope slots: 384 ticks apart before, 192 after. */
	prev = 0;
	prev_i = 0;
	for (i = 0; i < e.nrec; i++) {
		if (e.rec[i].kind != IMU_REC_GYRO ||
		    (e.rec[i].flags & IMU_REC_SETTLING) != 0)
			continue;
		if (prev != 0 && (prev_i < cfg) == (i < cfg))
			if (!T_EQ_U64(e.rec[i].t_ns - prev,
				(i < cfg ? SLOT_TICKS_104 :
					   SLOT_TICKS_104 / 2) *
				    TICK_US * 1000))
				t_diag("record %zu", i);
		prev = e.rec[i].t_ns;
		prev_i = i;
	}
	/*
	 * The same motion at the new full scales: +-8 g (244 ug/LSB) and
	 * +-1000 dps (35 mdps/LSB), before them +-4 g and +-500 dps.
	 */
	for (i = e.nrec; i-- > cfg;)
		if (e.rec[i].kind == IMU_REC_ACCEL) {
			check_near(e.rec[i].v[2], 1000000, 244, "accel z");
			break;
		}
	for (i = e.nrec; i-- > cfg;)
		if (e.rec[i].kind == IMU_REC_GYRO) {
			check_near(e.rec[i].v[0], 100000, 35, "gyro x");
			break;
		}
	for (i = cfg; i-- > 0;)
		if (e.rec[i].kind == IMU_REC_GYRO) {
			check_near(e.rec[i].v[0], 100000, 18, "gyro x before");
			break;
		}
	no_rules("reconfig stream");
}

/*
 * A reconfiguration with a FIFO nobody has drained for a second: the
 * drain with the sensors off reads it empty in one call (the drain hook
 * checks), and every sample of the old set-up comes out.
 */
static void
test_drain_reconfig_full(void)
{
	struct imu_config c = dflt(), c2;
	uint64_t last[4] = { 0 };
	size_t n[4] = { 0 };

	fresh();
	e.real_drain = true;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	sim_advance_us(&e.sim, 1000000);
	T_ASSERT(sim_fifo_level(&e.sim) > 4 * IMU_BURST_DEFAULT);
	c2 = config(52000, 4, 500, 30, 1600, 1);
	T_EQ_U32(imu_core_reconfig(&core, &c2), 0);
	T_EQ_U32(e.drain_calls, 1);
	T_EQ_U32(e.sim.cnt.words_out, e.sim.cnt.words_in);
	times_up(0, e.nrec, last, n);
	T_ASSERT(n[IMU_REC_GYRO] >= 103 && n[IMU_REC_GYRO] <= 105);
	T_EQ_U32(n[IMU_REC_ACCEL], n[IMU_REC_GYRO]);
	no_rules("reconfig with a full FIFO");
}

/* The self-test resets the counter too; sensor time still goes on. */
static void
test_drain_selftest(void)
{
	struct imu_config c = dflt();
	struct imu_selftest r;
	uint64_t last[4] = { 0 };
	size_t n[4] = { 0 }, n0;

	fresh();
	e.real_drain = true;
	T_EQ_U32(imu_core_start(&core, &c), 0);
	run_ms(1000);
	T_EQ_U32(imu_core_selftest(&core, &r), 0);
	n0 = e.nrec;
	run_ms(1000);
	T_EQ_U32(drain_all(), 0);
	times_up(0, e.nrec, last, n);
	if (T_ASSERT(e.nrec > n0))
		T_EQ_U32(e.rec[n0].flags & ~IMU_REC_SETTLING,
		    IMU_REC_CONFIG | IMU_REC_LOST);
	no_rules("self-test stream");
}

/*
 * A failed transfer in a drain is reported; the words stay in the FIFO
 * and the next drain carries on without a gap.
 */
static void
test_drain_nack(void)
{
	struct imu_config c = dflt();
	struct imu_core fresh_core;
	uint64_t prev;
	size_t i;
	bool more;
	int k;

	for (k = 0; k < 2; k++) {
		fresh();
		e.real_drain = true;
		T_EQ_U32(imu_core_start(&core, &c), 0);
		sim_advance_us(&e.sim, 500000);
		/* The status read, then the first burst. */
		e.fail_at = e.nxfer + k;
		T_EQ_U32(imu_core_drain(&core, &more), EIO);
		T_ASSERT(!more);
		e.fail_at = -1;
		run_ms(500);
		T_EQ_U32(drain_all(), 0);
		prev = 0;
		for (i = 0; i < e.nrec; i++) {
			if (e.rec[i].kind != IMU_REC_GYRO)
				continue;
			if (prev != 0)
				T_EQ_U64(e.rec[i].t_ns - prev,
				    SLOT_TICKS_104 * TICK_US * 1000);
			prev = e.rec[i].t_ns;
		}
		T_EQ_U32(core.stats.overruns, 0);
	}

	/* Not before a start. */
	imu_core_init(&fresh_core, &imu_part_asm330lhh, &ops, &e, &hooks);
	T_EQ_U32(imu_core_drain(&fresh_core, &more), EINVAL);
	T_ASSERT(!more);
}

static const struct t_case cases[] = {
	T_CASE(test_cfg_check),
	T_CASE(test_bad_config_no_io),
	T_CASE(test_start_golden),
	T_CASE(test_start_arm_hook),
	T_CASE(test_start_probe),
	T_CASE(test_start_nack_every_step),
	T_CASE(test_start_timeouts),
	T_CASE(test_ts_freq_fine),
	T_CASE(test_start_timestamp),
	T_CASE(test_settle_ends),
	T_CASE(test_catch_up),
	T_CASE(test_reinit_after_power_cycle),
	T_CASE(test_reinit_gives_up),
	T_CASE(test_check_mismatch),
	T_CASE(test_reconfig_all),
	T_CASE(test_reconfig_order),
	T_CASE(test_reconfig_nack),
	T_CASE(test_stop),
	T_CASE(test_selftest_pass),
	T_CASE(test_selftest_limits),
	T_CASE(test_selftest_fail_values),
	T_CASE(test_selftest_rounding),
	T_CASE(test_selftest_nack),
	T_CASE(test_selftest_no_data),
	T_CASE(test_drain_stream),
	T_CASE(test_drain_stream_ts_last),
	T_CASE(test_drain_int_stuck),
	T_CASE(test_drain_burst),
	T_CASE(test_drain_rounds),
	T_CASE(test_drain_slow_bus),
	T_CASE(test_drain_decimation),
	T_CASE(test_drain_freq_fine),
	T_CASE(test_drain_held_at_reinit),
	T_CASE(test_drain_overrun),
	T_CASE(test_drain_reinit),
	T_CASE(test_drain_reconfig),
	T_CASE(test_drain_reconfig_full),
	T_CASE(test_drain_selftest),
	T_CASE(test_drain_nack),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
