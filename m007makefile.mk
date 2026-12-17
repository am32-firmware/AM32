MCU := M007
PART := CH32M007

RISCV_SDK_PREFIX := tools/$(OSDIR)/riscv-embedded-gcc/bin/riscv-none-embed-
$(MCU)_CC := $(RISCV_SDK_PREFIX)gcc
$(MCU)_OBJCOPY := $(RISCV_SDK_PREFIX)objcopy

TARGETS_$(MCU) := $(call get_targets,$(MCU))

HAL_FOLDER_$(MCU) := $(HAL_FOLDER)/$(call lc,$(MCU))

# The core is RV32EC with a hardware multiplier and no divider (Zmmul).
# rv32emc with -mno-div is how the GCC 8 of the tools package spells it.
MCU_$(MCU) := -march=rv32emc -mno-div -mabi=ilp32e -msmall-data-limit=8 -mno-save-restore -nostartfiles -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -DMCU_FLASH_START=0x08000000
LDSCRIPT_$(MCU) := $(wildcard $(HAL_FOLDER_$(MCU))/*.ld)

SRC_BASE_DIR_$(MCU) := \
	$(HAL_FOLDER_$(MCU))/Drivers/Core \
	$(HAL_FOLDER_$(MCU))/Drivers/Peripheral/src \
	$(HAL_FOLDER_$(MCU))/Startup

CFLAGS_$(MCU) := \
	-I$(HAL_FOLDER_$(MCU))/Inc \
	-I$(HAL_FOLDER_$(MCU))/Drivers/Peripheral/inc \
	-I$(HAL_FOLDER_$(MCU))/Drivers/Core

SRC_DIR_$(MCU) := \
	$(SRC_BASE_DIR_$(MCU)) \
	$(HAL_FOLDER_$(MCU))/Src

CFLAGS_$(MCU) += \
	-D$(PART)

SRC_$(MCU) := $(foreach dir,$(SRC_DIR_$(MCU)),$(wildcard $(dir)/*.[cS]))
