# SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
# SPDX-License-Identifier: Apache-2.0
#
# Host unit tests for the portable driver code. Needs a C99 compiler and
# GNU make, no QNX SDP.
#
#   make check
#   make check CC=gcc CFLAGS="-Wall -Wextra -Werror -fsanitize=address,undefined -g"

CC	?= cc
CFLAGS	?= -Wall -Wextra -Werror -g
# Kept out of CFLAGS so a CFLAGS given on the command line cannot drop it.
STD	= -std=c99 -pedantic
CPPFLAGS += -I../include -I../src -I../st -I../sim -I../plugin

BUILD	= ../build/host
TESTS	= test_units test_st test_sim test_script test_fifo test_ring \
    test_core test_simdev test_opts test_state test_recovery test_sf_pack
BINS	= $(TESTS:%=$(BUILD)/%)

# Sources each test program links besides its own file and the harness.
SRCS_test_units = ../src/imu_part.c
SRCS_test_st = ../src/imu_st.c ../src/imu_part.c ../st/asm330lhh_reg.c
SRCS_test_sim = ../sim/asm330lhh_sim.c
SRCS_test_script = ../sim/asm330lhh_script.c ../sim/asm330lhh_sim.c
SRCS_test_fifo = ../src/imu_fifo.c ../src/imu_part.c
SRCS_test_ring = ../src/imu_ring.c
SRCS_test_core = ../src/imu_core.c ../src/imu_fifo.c ../src/imu_st.c \
    ../src/imu_part.c ../st/asm330lhh_reg.c ../sim/asm330lhh_sim.c
SRCS_test_opts = ../src/imu_opts.c ../src/imu_core.c ../src/imu_fifo.c \
    ../src/imu_st.c ../src/imu_part.c ../st/asm330lhh_reg.c
SRCS_test_simdev = ../src/imu_simdev.c ../src/imu_core.c ../src/imu_fifo.c \
    ../src/imu_st.c ../src/imu_part.c ../st/asm330lhh_reg.c \
    ../sim/asm330lhh_sim.c ../sim/asm330lhh_script.c
SRCS_test_state = ../src/imu_state.c
SRCS_test_recovery = ../src/imu_chip.c ../src/imu_state.c ../src/imu_core.c \
    ../src/imu_fifo.c ../src/imu_st.c ../src/imu_part.c ../st/asm330lhh_reg.c \
    ../sim/asm330lhh_sim.c
SRCS_test_sf_pack = ../plugin/imu_sf_pack.c

HARNESS	= t.c t.h
HDRS	= $(wildcard ../include/*.h ../src/*.h ../st/*.h ../sim/*.h \
    ../plugin/*.h)

.PHONY: all check clean FORCE
.DELETE_ON_ERROR:

all: $(BINS)

check: $(BINS)
	@fail=0; \
	for t in $(BINS); do \
		echo "# $${t##*/}"; \
		$$t || fail=1; \
	done; \
	exit $$fail

# Rebuild everything when the compiler or the flags change, so a run with
# sanitizers never reuses binaries built without them.
$(BUILD)/flags: FORCE | $(BUILD)
	@echo '$(CC) $(STD) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS)' | \
	    cmp -s - $@ || \
	    echo '$(CC) $(STD) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS)' > $@

.SECONDEXPANSION:
$(BINS): $(BUILD)/%: %.c $$(SRCS_$$*) $(HARNESS) $(HDRS) $(BUILD)/flags \
    | $(BUILD)
	$(CC) $(STD) $(CPPFLAGS) $(CFLAGS) -o $@ $< t.c $(SRCS_$*) $(LDFLAGS)

$(BUILD):
	mkdir -p $@

clean:
	rm -rf $(BUILD)
