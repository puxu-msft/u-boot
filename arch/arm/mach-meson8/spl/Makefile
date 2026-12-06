# SPDX-License-Identifier: GPL-2.0+
# 独立构建 Amlogic Meson8b 32 KiB 主线 SPL（与主线 U-Boot 共用 arm-none-eabi-gcc 与 ccache）。

CROSS_COMPILE ?= ccache arm-none-eabi-
CC      := $(CROSS_COMPILE)gcc
OBJCOPY := $(CROSS_COMPILE)objcopy
SIZE    := $(CROSS_COMPILE)size

CFLAGS  := -march=armv7-a -marm -msoft-float -Os -ffreestanding -fno-builtin \
           -fno-stack-protector -fno-PIE -fno-delete-null-pointer-checks -Wall -Wextra -Werror
LDFLAGS := -nostdlib -Wl,--build-id=none -T $(CURDIR)/spl.ld

OUT ?= $(CURDIR)/../../../../out/spl

all: $(OUT)/meson8b-spl.bin

$(OUT):
	@mkdir -p $(OUT)

$(OUT)/start.o: start.S | $(OUT)
	$(CC) $(CFLAGS) -c $< -o $@

$(OUT)/meson8b_spl.o: meson8b_spl.c | $(OUT)
	$(CC) $(CFLAGS) -c $< -o $@

$(OUT)/meson8b-spl.elf: $(OUT)/start.o $(OUT)/meson8b_spl.o spl.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(OUT)/start.o $(OUT)/meson8b_spl.o -o $@
	$(SIZE) $@

$(OUT)/meson8b-spl.bin: $(OUT)/meson8b-spl.elf
	$(OBJCOPY) -O binary $< $@
	@ls -l $@

clean:
	rm -rf $(OUT)

.PHONY: all clean
