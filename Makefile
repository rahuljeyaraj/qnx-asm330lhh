# SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
# SPDX-License-Identifier: Apache-2.0
#
# Builds the resource manager imu-asm330lhh for QNX SDP 8.0 (aarch64le)
# with qcc, and runs the host unit tests. See docs/build.md.
#
#   make          build build/aarch64le/imu-asm330lhh, the client imu-cat
#                 and the Pi check tool imu-check (needs the SDP
#                 environment, source <sdp>/qnxsdp-env.sh, and
#                 RPI_GPIO_INC)
#   make plugin   build the sensor service plug-in
#                 build/aarch64le/libimu_external_sensor.so (needs the SDP
#                 environment and its sf.sensor package, not RPI_GPIO_INC)
#   make check    build and run the host tests (gcc, no SDP needed)
#   make clean    remove build/
#   make help     list the targets

NAME	= imu-asm330lhh
OUT	= build/aarch64le
TARGET	= $(OUT)/$(NAME)
TOOL	= $(OUT)/imu-check
CAT	= $(OUT)/imu-cat
PLUGIN	= $(OUT)/libimu_external_sensor.so

# Directory holding sys/rpi_gpio.h from QNX's rpi-gpio project
# (<checkout>/resmgr/public). Required: the header is not in the SDP and
# not in this repository.
RPI_GPIO_INC ?=
RPI_GPIO_URL = https://gitlab.com/qnx/projects/rpi-gpio

QCC	= qcc -Vgcc_ntoaarch64le
# Copies the #ifdef __USAGE text of a source file into the binary, for
# "use imu-asm330lhh".
USEMSG	= usemsg

# Each source file is built with one of two flag sets:
#   QNX   start-up, resource manager, QNX platform layer and tools;
#         QNX OS headers and rpi_gpio's header
#   PORT  portable C99; only standard C headers, also built by the host
#         tests. ST's register driver in st/ and the simulated chip in
#         sim/ are portable too.
QNX_SRCS = src/imu_main.c src/imu_qnx.c src/imu_resmgr.c
PORT_SRCS = src/imu_part.c src/imu_st.c src/imu_core.c src/imu_fifo.c \
    src/imu_ring.c src/imu_simdev.c src/imu_opts.c src/imu_state.c \
    src/imu_chip.c
ST_SRCS	= st/asm330lhh_reg.c
SIM_SRCS = sim/asm330lhh_sim.c sim/asm330lhh_script.c

QNX_CFLAGS = -std=gnu11 -Wall -Wextra -Werror -I$(RPI_GPIO_INC)
PORT_CFLAGS = -std=c99 -Wall -Wextra -Werror

COMMON_CFLAGS = -O2 -g -Iinclude -Ist -Isim $(DEPFLAGS)
# Header dependencies. qcc ignores a bare -MMD, so pass it to the
# preprocessor directly, which also needs the object name (-MT).
DEPFLAGS = -Wp,-MMD,$(@:.o=.d),-MP,-MT,$@
LDLIBS	= -lslog2 -lsecpol

QNX_OBJS = $(QNX_SRCS:src/%.c=$(OUT)/%.o)
PORT_OBJS = $(PORT_SRCS:src/%.c=$(OUT)/%.o)
ST_OBJS	= $(ST_SRCS:st/%.c=$(OUT)/%.o)
SIM_OBJS = $(SIM_SRCS:sim/%.c=$(OUT)/%.o)
OBJS	= $(QNX_OBJS) $(PORT_OBJS) $(ST_OBJS) $(SIM_OBJS)
# The tool links the platform layer of the driver build and nothing
# else: it talks to the chip through the bus operations directly.
TOOL_OBJS = $(OUT)/imu-check.o $(OUT)/imu_qnx.o
# The client needs only the public header, as an application would.
CAT_OBJS = $(OUT)/imu-cat.o
# The sensor service plug-in is a client of the driver too. It needs the
# Sensor Framework headers of the SDP package sf.sensor.
PLUGIN_SRCS = plugin/imu_sf.c plugin/imu_sf_pack.c
PLUGIN_OBJS = $(PLUGIN_SRCS:plugin/%.c=$(OUT)/%.o)
SF_HEADER = $(QNX_TARGET)/usr/include/sensor/external_sensor_api.h

.DEFAULT_GOAL = all
.PHONY: all plugin check clean help
# qcc can leave a partial object behind when the compiler fails.
.DELETE_ON_ERROR:

# Goals that run qcc. check, clean and help work without the SDP.
QCC_GOALS = $(filter-out check clean help,$(or $(MAKECMDGOALS),all))

ifneq ($(QCC_GOALS),)
ifeq ($(QNX_TARGET),)
$(error QNX_TARGET is not set. Run "source <sdp>/qnxsdp-env.sh" first; see docs/build.md)
endif
endif

# Goals that need rpi_gpio's header: all but the plug-in.
RPI_GOALS = $(filter-out plugin,$(QCC_GOALS))
ifneq ($(RPI_GOALS),)
ifeq ($(RPI_GPIO_INC),)
$(error RPI_GPIO_INC is not set. Clone $(RPI_GPIO_URL) and pass RPI_GPIO_INC=<checkout>/resmgr/public; see docs/build.md)
endif
ifeq ($(wildcard $(RPI_GPIO_INC)/sys/rpi_gpio.h),)
$(error $(RPI_GPIO_INC)/sys/rpi_gpio.h not found. RPI_GPIO_INC must name <checkout>/resmgr/public of $(RPI_GPIO_URL))
endif
endif

all: $(TARGET) $(TOOL) $(CAT)

$(TARGET): $(OBJS)
	$(QCC) -o $@ $(OBJS) $(LDLIBS)
	$(USEMSG) $@ src/imu_main.c

$(TOOL): $(TOOL_OBJS)
	$(QCC) -o $@ $(TOOL_OBJS)

$(CAT): $(CAT_OBJS)
	$(QCC) -o $@ $(CAT_OBJS)
	$(USEMSG) $@ tools/imu-cat.c

plugin: $(PLUGIN)

$(PLUGIN): $(PLUGIN_OBJS)
	$(QCC) -shared -Wl,-z,defs -o $@ $(PLUGIN_OBJS) -lsensor_utils

$(PLUGIN_OBJS): $(OUT)/%.o: plugin/%.c | $(OUT) $(SF_HEADER)
	$(QCC) -O2 -g -fPIC -Iinclude $(DEPFLAGS) -std=gnu11 -Wall -Wextra \
	    -Werror -c -o $@ $<

$(SF_HEADER):
	@echo "$@ not found. Install the SDP package sf.sensor; see docs/build.md" >&2
	@false

$(OUT)/imu-cat.o: tools/imu-cat.c | $(OUT)
	$(QCC) -O2 -g -Iinclude $(DEPFLAGS) -std=gnu11 -Wall -Wextra -Werror \
	    -c -o $@ $<

$(QNX_OBJS): $(OUT)/%.o: src/%.c | $(OUT)
	$(QCC) $(COMMON_CFLAGS) $(QNX_CFLAGS) -c -o $@ $<

$(OUT)/imu-check.o: tools/imu-check.c | $(OUT)
	$(QCC) $(COMMON_CFLAGS) $(QNX_CFLAGS) -Isrc -c -o $@ $<

$(PORT_OBJS): $(OUT)/%.o: src/%.c | $(OUT)
	$(QCC) $(COMMON_CFLAGS) $(PORT_CFLAGS) -c -o $@ $<

$(ST_OBJS): $(OUT)/%.o: st/%.c | $(OUT)
	$(QCC) $(COMMON_CFLAGS) $(PORT_CFLAGS) -c -o $@ $<

$(SIM_OBJS): $(OUT)/%.o: sim/%.c | $(OUT)
	$(QCC) $(COMMON_CFLAGS) $(PORT_CFLAGS) -c -o $@ $<

$(OUT):
	mkdir -p $@

check:
	$(MAKE) -C tests check

clean:
	rm -rf build

help:
	@echo "Targets:"
	@echo "  all    build $(TARGET), $(CAT) and $(TOOL)"
	@echo "         (default; needs the QNX SDP and RPI_GPIO_INC)"
	@echo "  plugin build $(PLUGIN)"
	@echo "         (needs the QNX SDP with its sf.sensor package)"
	@echo "  check  build and run the host tests (needs gcc)"
	@echo "  clean  remove build/"

# Header dependencies from the last qcc build. Read only for qcc goals: on
# Windows they hold drive-letter paths that other hosts' make rejects.
ifneq ($(QCC_GOALS),)
-include $(OBJS:.o=.d) $(OUT)/imu-check.d $(OUT)/imu-cat.d \
    $(PLUGIN_OBJS:.o=.d)
endif
