# Makefile for ofrep-client host-based unit tests
#
# Compiles ofrep_core.c for Linux/macOS against the system cJSON (the same
# library ESP-IDF's `json` component vendors) and runs the Unity-compatible
# suite without ESP-IDF or hardware. unity_compat.h and the ESP-IDF stubs come
# from packages/components/host-test. `just components::test` runs every
# component suite.
#
# cJSON: libcjson-dev on Debian/Ubuntu (CI's `components` suite installs it),
# `brew install cjson` on macOS.
#
# Usage:
#   make test     — build and run tests (default)
#   make clean    — remove build artefacts

CC     = gcc
HOST_TEST = ../../host-test

CJSON_CFLAGS ?= $(shell pkg-config --cflags libcjson 2>/dev/null || echo -I/usr/include/cjson -I/opt/homebrew/include/cjson -I/usr/local/include/cjson)
CJSON_LIBS   ?= $(shell pkg-config --libs libcjson 2>/dev/null || echo -L/opt/homebrew/lib -L/usr/local/lib -lcjson)

CFLAGS = -std=c11 -Wall -Wextra -Werror \
         -Wno-unused-function \
         -fsanitize=address,undefined -fno-omit-frame-pointer \
         -I../include \
         -I$(HOST_TEST) \
         $(CJSON_CFLAGS)

SRCS   = test_ofrep_core.c ../ofrep_core.c
TARGET = test_runner

.PHONY: all test clean

all: test

test: $(TARGET)
	./$(TARGET)

$(TARGET): $(SRCS) ../include/ofrep_core.h $(HOST_TEST)/unity_compat.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) $(CJSON_LIBS) -lm

clean:
	rm -f $(TARGET)
