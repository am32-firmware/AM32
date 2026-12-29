MCU := A13X
PART := MCXA13X

MCU_LC := $(call lc,$(MCU))

# OpenOCD has no MCXA13X support, so there is no openocd.cfg to copy.
# Debug with pyOCD, J-Link or NXP LinkServer instead.
NO_OPENOCD_$(MCU) := 1

TARGETS_$(MCU) := $(call get_targets,$(MCU))

# A parallel family build must have one writer for the shared VS Code files.
# Prefer an explicit target, otherwise use the original MCXA133 build.
DEBUG_TARGET_$(MCU) := $(firstword $(filter $(TARGETS_$(MCU)),$(MAKECMDGOALS)) MR_ESC_SINGLE_A13X)

HAL_FOLDER_$(MCU) := $(HAL_FOLDER)/$(MCU_LC)

MCU_$(MCU) := -mcpu=cortex-m33+nodsp -mthumb
LDSCRIPT_$(MCU) := $(HAL_FOLDER_$(MCU))/MCXA13X_FLASH.ld
PREPROCESS_LDSCRIPT_$(MCU) := 1

SRC_BASE_DIR_$(MCU) := \
	$(HAL_FOLDER_$(MCU))/Startup \
	$(HAL_FOLDER_$(MCU))/Drivers/src

SRC_DIR_$(MCU) := $(SRC_BASE_DIR_$(MCU)) \
	$(HAL_FOLDER_$(MCU))/Src

CFLAGS_$(MCU) := \
	-I$(HAL_FOLDER_$(MCU))/Inc \
	-I$(HAL_FOLDER_$(MCU))/Drivers/inc \
	-I$(HAL_FOLDER_$(MCU))/CMSIS

# Both variants use the shared A13X peripheral definitions from the A133 SDK.
CFLAGS_$(MCU) += \
	 -D$(PART) \
	 -DCPU_MCXA133VFM

SRC_$(MCU) := $(foreach dir,$(SRC_DIR_$(MCU)),$(wildcard $(dir)/*.[cs]))
