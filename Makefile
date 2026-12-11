# Duet3Expansion Master Makefile
# Builds firmware for various Duet 3 expansion boards

# Cross-compiler toolchain (relative to project root)
# 3.6.x needs 13.2.Rel1, see the Building RepRapFirmware wiki page
ARM_GNU_TOOLCHAIN_VERSION ?= 15.2.rel1
ifeq ($(OS),Windows_NT)
HOST_ARCH_RAW := $(subst AMD64,x86_64,$(subst ARM64,aarch64,$(PROCESSOR_ARCHITECTURE)))
else
HOST_ARCH_RAW := $(shell uname -m)
HOST_OS_RAW := $(shell uname -s)
endif

ifeq ($(HOST_ARCH_RAW),aarch64)
ARM_GNU_TOOLCHAIN_HOST_ARCH := aarch64
else ifeq ($(HOST_ARCH_RAW),arm64)
ARM_GNU_TOOLCHAIN_HOST_ARCH := aarch64
else ifeq ($(HOST_ARCH_RAW),x86_64)
ARM_GNU_TOOLCHAIN_HOST_ARCH := x86_64
else ifeq ($(HOST_ARCH_RAW),amd64)
ARM_GNU_TOOLCHAIN_HOST_ARCH := x86_64
else
ARM_GNU_TOOLCHAIN_HOST_ARCH := $(HOST_ARCH_RAW)
endif

ifeq ($(OS),Windows_NT)
ARM_GNU_TOOLCHAIN_HOST := mingw-w64-$(ARM_GNU_TOOLCHAIN_HOST_ARCH)
else ifeq ($(HOST_OS_RAW),Darwin)
ARM_GNU_TOOLCHAIN_HOST := darwin-$(subst aarch64,arm64,$(ARM_GNU_TOOLCHAIN_HOST_ARCH))
else
ARM_GNU_TOOLCHAIN_HOST := $(ARM_GNU_TOOLCHAIN_HOST_ARCH)
endif

# An empty scan would compile nothing and leave the link failing on missing objects, so stop here instead
ifeq ($(wildcard src/*),)
$(error No sources found under src - is the checkout complete?)
endif

CROSS_COMPILE ?= ../arm-gnu-toolchain-$(ARM_GNU_TOOLCHAIN_VERSION)-$(ARM_GNU_TOOLCHAIN_HOST)-arm-none-eabi/bin/arm-none-eabi-
export CROSS_COMPILE

# CRC appender, taken from PATH unless overridden
CRC_APPENDER ?= CrcAppender
export CRC_APPENDER

# Toolchain programs
CC  := $(CROSS_COMPILE)gcc
CXX := $(CROSS_COMPILE)g++
AS  := $(CROSS_COMPILE)gcc
AR  := $(CROSS_COMPILE)ar
LD  := $(CROSS_COMPILE)g++
OBJCOPY := $(CROSS_COMPILE)objcopy
SIZE := $(CROSS_COMPILE)size
export CC CXX AS AR LD OBJCOPY SIZE

# External library root
LIBRARIES_DIR ?= ..

# Quiet build support (Linux kernel style)
# Use V=1 for verbose output
ifeq ($(V),1)
    Q :=
    VERBOSE :=
else
    Q := @
    VERBOSE := -s
endif
export Q VERBOSE

# Debug build support
# Use DEBUG=1 to build with debug symbols and reduced optimization
# Indent conditional bodies with spaces: Make reads a tab-indented line that is not a variable assignment as a recipe, and there is no target yet
ifeq ($(DEBUG),1)
    DEBUG_FLAGS := -g3 -Og -DDEBUG
    $(info Building with debug symbols enabled)
else
    DEBUG_FLAGS :=
endif
export DEBUG_FLAGS

# Default target
.DEFAULT_GOAL := help

# Available build configurations
CONFIGS := EXP3HC EXP1XD EXP1HCL TOOL1LC SAMMYC21 SZP M23CL F3PTB TOOL1RR TOOL0DELTA TOOLINDX NodeTrix

# Declare all board targets as phony
.PHONY: $(CONFIGS)

# Print available targets
.PHONY: help
help:
	$(Q)echo ""
	$(Q)echo "Duet3Expansion Build System"
	$(Q)echo "============================"
	$(Q)echo ""
	$(Q)echo "Build targets:"
	$(Q)echo "  EXP1HCL             - Duet 3 Expansion 1HCL (SAME51)"
	$(Q)echo "  EXP1XD              - Duet 3 Expansion 1XD (SAMC21)"
	$(Q)echo "  EXP3HC              - Duet 3 Expansion 3HC (SAME51)"
	$(Q)echo "  F3PTB               - F3PTB (SAME51)"
	$(Q)echo "  M23CL               - M23CL (SAME51)"
	$(Q)echo "  SAMMYC21            - Sammy C21 (SAMC21)"
	$(Q)echo "  SZP                 - SZP (SAMC21)"
	$(Q)echo "  TOOL1LC             - Duet 3 Tool 1LC (SAMC21)"
	$(Q)echo "  TOOL1RR             - Tool 1RR (SAME51)"
	$(Q)echo "  TOOL0DELTA          - Tool 0DELTA (SAME51)"
	$(Q)echo "  TOOLINDX            - Tool Index (SAME51)"
	$(Q)echo "  NodeTrix            - STM32 tool board (STM32H5)"
	$(Q)echo ""
	$(Q)echo "Other targets:"
	$(Q)echo "  all                 - Build all configurations"
	$(Q)echo "  clean               - Clean all build outputs"
	$(Q)echo "  clean-all           - Clean all build outputs and libraries"
	$(Q)echo "  clean-<config>      - Clean specific configuration"
	$(Q)echo "  test-toolchain      - Verify toolchain is accessible"
	$(Q)echo ""
	$(Q)echo "Environment variables:"
	$(Q)echo "  CROSS_COMPILE       - Toolchain prefix (default: $(CROSS_COMPILE))"
	$(Q)echo "  V=1                 - Enable verbose build output"
	$(Q)echo "  DEBUG=1             - Build with debug symbols (-g3 -Og)"
	$(Q)echo ""
	$(Q)echo "Examples:"
	$(Q)echo "  make EXP3HC                                # Build EXP3HC firmware"
	$(Q)echo "  make EXP1XD V=1                            # Build with verbose output"
# Build all configurations
.PHONY: all
all:
	$(Q)for config in $(CONFIGS); do \
		$(MAKE) "$$config" || exit 1; \
	done

# Verify toolchain
.PHONY: test-toolchain
test-toolchain:
	$(Q)echo "Testing toolchain..."
	$(Q)if [ ! -f "$(CC)" ]; then \
		echo "ERROR: Toolchain not found at: $(CC)"; \
		echo "Please install the ARM GCC toolchain and set CROSS_COMPILE"; \
		exit 1; \
	fi
	$(Q)echo "Toolchain: $(CROSS_COMPILE)"
	$(Q)$(CC) --version | head -n 1
	$(Q)echo "Toolchain OK"

# Common library build rules (to avoid duplicate recipes in board makefiles)
# Phony so the sub-make always gets to decide: an archive left behind by a failed library build is otherwise never retried
.PHONY: $(LIBRARIES_DIR)/CoreN2G/SAME5x_CAN_RTOS/libCoreN2G.a \
        $(LIBRARIES_DIR)/CoreN2G/SAMC21_CAN_RTOS/libCoreN2G.a \
        $(LIBRARIES_DIR)/CoreN2G/STM32H5_CAN_RTOS/libCoreN2G.a \
        $(LIBRARIES_DIR)/RRFLibraries/SAME51_RTOS/libRRFLibraries.a \
        $(LIBRARIES_DIR)/RRFLibraries/SAMC21_RTOS/libRRFLibraries.a \
        $(LIBRARIES_DIR)/RRFLibraries/STM32H5_RTOS/libRRFLibraries.a \
        $(LIBRARIES_DIR)/FreeRTOS/SAME51/libFreeRTOS.a \
        $(LIBRARIES_DIR)/FreeRTOS/SAMC21/libFreeRTOS.a \
        $(LIBRARIES_DIR)/FreeRTOS/STM32H5/libFreeRTOS.a \
        $(LIBRARIES_DIR)/CANlib/SAME51_RTOS/libCANlib.a \
        $(LIBRARIES_DIR)/CANlib/SAMC21_RTOS/libCANlib.a \
        $(LIBRARIES_DIR)/CANlib/STM32H5_RTOS/libCANlib.a \
        $(LIBRARIES_DIR)/Qfplib-M0-full/SAMC21/libQfplib-M0-full.a

$(LIBRARIES_DIR)/CoreN2G/SAME5x_CAN_RTOS/libCoreN2G.a:
	$(Q)echo "  BUILD   CoreN2G/SAME5x_CAN_RTOS"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/CoreN2G SAME5x_CAN_RTOS

$(LIBRARIES_DIR)/RRFLibraries/SAME51_RTOS/libRRFLibraries.a:
	$(Q)echo "  BUILD   RRFLibraries/SAME51_RTOS"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/RRFLibraries SAME51_RTOS

$(LIBRARIES_DIR)/FreeRTOS/SAME51/libFreeRTOS.a:
	$(Q)echo "  BUILD   FreeRTOS/SAME51"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/FreeRTOS SAME51 FREERTOS_CONFIG_DIR="$(CURDIR)/src"

$(LIBRARIES_DIR)/CANlib/SAME51_RTOS/libCANlib.a:
	$(Q)echo "  BUILD   CANlib/SAME51_RTOS"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/CANlib SAME51_RTOS

$(LIBRARIES_DIR)/CoreN2G/SAMC21_CAN_RTOS/libCoreN2G.a:
	$(Q)echo "  BUILD   CoreN2G/SAMC21_CAN_RTOS"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/CoreN2G SAMC21_CAN_RTOS

$(LIBRARIES_DIR)/RRFLibraries/SAMC21_RTOS/libRRFLibraries.a:
	$(Q)echo "  BUILD   RRFLibraries/SAMC21_RTOS"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/RRFLibraries SAMC21_RTOS

$(LIBRARIES_DIR)/FreeRTOS/SAMC21/libFreeRTOS.a:
	$(Q)echo "  BUILD   FreeRTOS/SAMC21"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/FreeRTOS SAMC21 FREERTOS_CONFIG_DIR="$(CURDIR)/src"

$(LIBRARIES_DIR)/CANlib/SAMC21_RTOS/libCANlib.a:
	$(Q)echo "  BUILD   CANlib/SAMC21_RTOS"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/CANlib SAMC21_RTOS

$(LIBRARIES_DIR)/Qfplib-M0-full/SAMC21/libQfplib-M0-full.a:
	$(Q)echo "  BUILD   Qfplib-M0-full/SAMC21"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/Qfplib-M0-full SAMC21

$(LIBRARIES_DIR)/CoreN2G/STM32H5_CAN_RTOS/libCoreN2G.a:
	$(Q)echo "  BUILD   CoreN2G/STM32H5_CAN_RTOS"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/CoreN2G STM32H5_CAN_RTOS

$(LIBRARIES_DIR)/RRFLibraries/STM32H5_RTOS/libRRFLibraries.a:
	$(Q)echo "  BUILD   RRFLibraries/STM32H5_RTOS"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/RRFLibraries STM32H5_RTOS

$(LIBRARIES_DIR)/FreeRTOS/STM32H5/libFreeRTOS.a:
	$(Q)echo "  BUILD   FreeRTOS/STM32H5"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/FreeRTOS STM32H5 FREERTOS_CONFIG_DIR="$(CURDIR)/src"

$(LIBRARIES_DIR)/CANlib/STM32H5_RTOS/libCANlib.a:
	$(Q)echo "  BUILD   CANlib/STM32H5_RTOS"
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/CANlib STM32H5_RTOS

# Include the specific makefile based on the target
# Only include one at a time to avoid conflicts
ifneq ($(MAKECMDGOALS),)
ifneq ($(MAKECMDGOALS),all)
ifneq ($(MAKECMDGOALS),clean)
ifneq ($(MAKECMDGOALS),help)
ifneq ($(MAKECMDGOALS),test-toolchain)
ifeq ($(findstring clean-,$(MAKECMDGOALS)),)
# Include only the makefile for the requested target
ifeq ($(MAKECMDGOALS),EXP1HCL)
-include Makefiles/EXP1HCL.mk
endif
ifeq ($(MAKECMDGOALS),EXP1XD)
-include Makefiles/EXP1XD.mk
endif
ifeq ($(MAKECMDGOALS),EXP3HC)
-include Makefiles/EXP3HC.mk
endif
ifeq ($(MAKECMDGOALS),F3PTB)
-include Makefiles/F3PTB.mk
endif
ifeq ($(MAKECMDGOALS),M23CL)
-include Makefiles/M23CL.mk
endif
ifeq ($(MAKECMDGOALS),SAMMYC21)
-include Makefiles/SAMMYC21.mk
endif
ifeq ($(MAKECMDGOALS),SZP)
-include Makefiles/SZP.mk
endif
ifeq ($(MAKECMDGOALS),TOOL1LC)
-include Makefiles/TOOL1LC.mk
endif
ifeq ($(MAKECMDGOALS),TOOL1RR)
-include Makefiles/TOOL1RR.mk
endif
ifeq ($(MAKECMDGOALS),TOOL0DELTA)
-include Makefiles/TOOL0DELTA.mk
endif
ifeq ($(MAKECMDGOALS),TOOLINDX)
-include Makefiles/TOOLINDX.mk
endif
ifeq ($(MAKECMDGOALS),NodeTrix)
-include Makefiles/NodeTrix.mk
endif
endif
endif
endif
endif
endif
endif

# Generic clean target
.PHONY: clean
clean:
	$(Q)echo "Cleaning all build outputs..."
	$(Q)for config in $(CONFIGS); do \
		if [ -d "$$config" ]; then \
			echo "  RM      $$config"; \
			rm -rf "$$config"; \
		fi; \
	done
	$(Q)echo "Clean complete"

# Clean all including libraries
.PHONY: clean-all
clean-all: clean
	$(Q)echo "Cleaning library dependencies..."
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/FreeRTOS clean
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/CoreN2G clean
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/RRFLibraries clean
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/CANlib clean
	$(Q)$(MAKE) $(VERBOSE) -C $(LIBRARIES_DIR)/Qfplib-M0-full clean
	$(Q)echo "Clean all complete"
