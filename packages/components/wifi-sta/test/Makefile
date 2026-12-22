# Makefile for the wifi-sta host suite
#
# Compiles wifi_sta.c and wifi_sta_retry.c against faked ESP-IDF calls
# (fakes/), without ESP-IDF or hardware. unity_compat.h, esp_err.h and
# esp_log.h come from packages/components/host-test. `just components::test`
# runs every component suite.
#
# Usage:
#   make test     — build and run tests (default)
#   make clean    — remove build artefacts

CC     = gcc
HOST_TEST = ../../host-test

CFLAGS = -std=gnu11 -Wall -Wextra -Werror \
         -Wno-unused-function \
         -fsanitize=address,undefined -fno-omit-frame-pointer \
         -I../include -I.. -Ifakes \
         -I$(HOST_TEST)

SRCS   = test_wifi_sta.c fakes/fakes.c ../wifi_sta.c ../wifi_sta_retry.c
TARGET = test_runner

.PHONY: all test clean

all: test

test: $(TARGET)
	./$(TARGET)

$(TARGET): $(SRCS) $(wildcard fakes/*.h fakes/freertos/*.h) ../include/wifi_sta.h ../wifi_sta_retry.h $(HOST_TEST)/unity_compat.h
	$(CC) $(CFLAGS) -o $@ $(SRCS)

clean:
	rm -f $(TARGET)
