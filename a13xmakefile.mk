MCU := A13X
PART := MCXA13X

MCU_LC := $(call lc,$(MCU))

# OpenOCD has no MCXA13X support, so there is no openocd.cfg to copy.
# Debug with pyOCD, J-Link or NXP LinkServer instead.
NO_OPENOCD_$(MCU) := 1

TARGETS_$(MCU) := $(call get_targets,$(MCU))

HAL_FOLDER_$(MCU) := $(HAL_FOLDER)/$(MCU_LC)

MCU_$(MCU) := -mcpu=cortex-m33+nodsp -mthumb
LDSCRIPT_$(MCU) := $(wildcard $(HAL_FOLDER_$(MCU))/*.ld)

# The standard board targets build the A133. Include the A132 in both groups.
.PHONY: a132 a133
all a13x: a132
a133: $(TARGETS_$(MCU))

# Share the release directory, but keep debug.elf and debug.svd separate.
ifneq ($(strip $(TARGETS_A13X)),)
a132:
	$(QUIET)$(MAKE) $(TARGETS_A13X) MCU_TYPES=A13X OBJ=$(OBJ)/a132 BIN_DIR=$(BIN_DIR) \
		$(foreach board,$(TARGETS_A13X),$(board)_FILE_NAME=$(board:_A13X=_64K_A13X)) \
		LDFLAGS_A13X="$(LDFLAGS_A13X) -Wl,--defsym=MCXA132=1"
endif

SRC_BASE_DIR_$(MCU) := \
	$(HAL_FOLDER_$(MCU))/Startup \
	$(HAL_FOLDER_$(MCU))/Drivers/src

SRC_DIR_$(MCU) := $(SRC_BASE_DIR_$(MCU)) \
	$(HAL_FOLDER_$(MCU))/Src

CFLAGS_$(MCU) := \
	-I$(HAL_FOLDER_$(MCU))/Inc \
	-I$(HAL_FOLDER_$(MCU))/Drivers/inc \
	-I$(HAL_FOLDER_$(MCU))/CMSIS

CFLAGS_$(MCU) += \
	 -D$(PART) \
	 -DCPU_MCXA133VFM

SRC_$(MCU) := $(foreach dir,$(SRC_DIR_$(MCU)),$(wildcard $(dir)/*.[cs]))
