# SPDX-License-Identifier: GPL-2.0

obj-y	+= init.o
obj-y	+= netfabric.o
ifndef CONFIG_XPL_BUILD
obj-y	+= boot_control.o
obj-y	+= save_boot_params.o
endif
obj-$(CONFIG_ARMV8_PSCI) += psci.o
obj-$(CONFIG_ARMV8_PSCI) += psci_entry.o
obj-$(CONFIG_$(PHASE_)ZX279131_DDR_INIT) += spl_console.o
obj-$(CONFIG_$(PHASE_)ZX279131_DDR_INIT) += spl_watchdog.o
obj-$(CONFIG_$(PHASE_)ZX279131_DDR_INIT) += spl_time.o
obj-$(CONFIG_$(PHASE_)ZX279131_DDR_INIT) += spl_jump.o
obj-$(CONFIG_$(PHASE_)ZX279131_DDR_INIT) += ddr.o
obj-$(CONFIG_$(PHASE_)ZX279131_DDR_INIT) += spl.o
obj-$(CONFIG_$(PHASE_)ZX279131_SFC_READ) += spl_sfc.o
obj-$(CONFIG_$(PHASE_)ZX279131_BOOT_YMODEM) += spl_ymodem.o
obj-$(CONFIG_$(PHASE_)ZX279131_BOOT_YMODEM) += spl_ymodem_hw.o
obj-$(CONFIG_$(PHASE_)ZX279131_DDR_IRAM_TEST) += spl_ddr_iram_test.o
obj-$(CONFIG_$(PHASE_)ZX279131_DDR_IRAM_TEST) += spl_ddr_iram_test_entry.o
obj-$(CONFIG_$(PHASE_)ZX279131_DDR_IRAM_TEST) += spl_ddr_iram_test_variant.o
