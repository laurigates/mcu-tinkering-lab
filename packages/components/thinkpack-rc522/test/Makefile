# Makefile for the thinkpack-rc522 host suite
#
# Builds rc522_driver.c against faked ESP-IDF calls (fakes/) once per consumer,
# with the board that consumer's own sdkconfig.defaults selects, and checks the
# pins the driver claims against the consumer's WIRING.md (#1173). Then checks
# that a consumer that selects no board does not compile.
# `just components::test` runs every component suite.
#
# Usage:
#   make test     — build and run tests (default)
#   make clean    — remove build artefacts

CC        = gcc
HOST_TEST = ../../host-test
PACKAGES  = ../../..

CFLAGS = -std=gnu11 -Wall -Wextra -Werror \
         -Wno-unused-function -Wno-missing-field-initializers \
         -fsanitize=address,undefined -fno-omit-frame-pointer \
         -I../include -Ifakes -I$(HOST_TEST)

# The CONFIG_THINKPACK_RC522_*=y lines of a consumer's sdkconfig.defaults, as -D flags.
board = $(shell sed -n 's/^\(CONFIG_THINKPACK_RC522_[A-Z0-9_]*\)=y$$/-D\1=1/p' $(PACKAGES)/$(1)/sdkconfig.defaults)

SRCS = test_rc522_pins.c ../rc522_driver.c
DEPS = $(SRCS) ../include/thinkpack_rc522.h $(wildcard fakes/*.h fakes/*/*.h)

.PHONY: all test unset clean

all: test

# <sck> <miso> <mosi> <cs> <rst>
test: finderbox_test_runner scavenger_hunt_test_runner unset
	./finderbox_test_runner 12 13 11 10 14
	./scavenger_hunt_test_runner 7 8 9 5 4

finderbox_test_runner: $(DEPS) $(PACKAGES)/thinkpack/finderbox/sdkconfig.defaults
	$(CC) $(CFLAGS) $(call board,thinkpack/finderbox) -o $@ $(SRCS)

scavenger_hunt_test_runner: $(DEPS) $(PACKAGES)/games/nfc-scavenger-hunt/sdkconfig.defaults
	$(CC) $(CFLAGS) $(call board,games/nfc-scavenger-hunt) -o $@ $(SRCS)

unset: $(DEPS)
	@if out=$$($(CC) $(CFLAGS) -fsyntax-only test_rc522_pins.c 2>&1); then \
		echo "FAIL: thinkpack_rc522.h compiles with no board selected" >&2; exit 1; \
	elif ! echo "$$out" | grep -q 'CONFIG_THINKPACK_RC522_BOARD_'; then \
		echo "$$out" >&2; exit 1; \
	fi

clean:
	rm -f finderbox_test_runner scavenger_hunt_test_runner
