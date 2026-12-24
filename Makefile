######################################################################
# Portable Makefile for freertos-imu-stm32
#
# WHY THIS EXISTS
#   STM32CubeIDE generates its own makefile inside Debug/, but Debug/
#   is gitignored, so a fresh clone of this repo has no build system.
#   That means nobody without CubeIDE installed can build it, and CI
#   has nothing to run. This file fixes that: it builds the same
#   sources from the repo root with nothing but arm-none-eabi-gcc.
#
# USAGE
#   make              -> Release build (-Os), the honest size figure
#   make DEBUG=1      -> Debug build (-O0 -g3), matches CubeIDE Debug
#   make clean
#   make size         -> print flash/RAM usage
#
# Target: STM32F401RE, Cortex-M4F
######################################################################

TARGET    := freertos_imu
BUILD_DIR := build

# ---- toolchain ------------------------------------------------------
PREFIX  := arm-none-eabi-
CC      := $(PREFIX)gcc
AS      := $(PREFIX)gcc -x assembler-with-cpp
CP      := $(PREFIX)objcopy
SZ      := $(PREFIX)size

# ---- core flags -----------------------------------------------------
# STM32F401RE has a single-precision FPU. If the project was configured
# for soft float, change FPU/FLOAT_ABI to -mfloat-abi=soft and drop
# -mfpu, otherwise the link will fail on an ABI mismatch.
CPU       := -mcpu=cortex-m4
FPU       := -mfpu=fpv4-sp-d16
FLOAT_ABI := -mfloat-abi=hard
MCU       := $(CPU) -mthumb $(FPU) $(FLOAT_ABI)

C_DEFS := -DUSE_HAL_DRIVER -DSTM32F401xE

# ---- optimisation ---------------------------------------------------
ifeq ($(DEBUG),1)
  OPT      := -O0
  DBG      := -g3 -gdwarf-2
  C_DEFS   += -DDEBUG
else
  OPT      := -Os
  DBG      :=
endif

# ---- sources --------------------------------------------------------
# Wildcards rather than hardcoded lists, so adding a file to Core/Src
# does not require editing this makefile.
HAL_SRCS := $(wildcard Drivers/STM32F4xx_HAL_Driver/Src/*.c)
# CubeIDE ships *_template.c files that are not meant to be compiled.
HAL_SRCS := $(filter-out %_template.c,$(HAL_SRCS))

FREERTOS_DIR := Middlewares/Third_Party/FreeRTOS/Source

C_SOURCES := \
  $(wildcard Core/Src/*.c) \
  $(HAL_SRCS) \
  $(wildcard $(FREERTOS_DIR)/*.c) \
  $(wildcard $(FREERTOS_DIR)/CMSIS_RTOS/*.c) \
  $(wildcard $(FREERTOS_DIR)/CMSIS_RTOS_V2/*.c) \
  $(FREERTOS_DIR)/portable/MemMang/heap_4.c \
  $(FREERTOS_DIR)/portable/GCC/ARM_CM4F/port.c

ASM_SOURCES := $(wildcard Core/Startup/*.s)

# ---- includes -------------------------------------------------------
C_INCLUDES := \
  -ICore/Inc \
  -IDrivers/STM32F4xx_HAL_Driver/Inc \
  -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
  -IDrivers/CMSIS/Include \
  -I$(FREERTOS_DIR)/include \
  -I$(FREERTOS_DIR)/CMSIS_RTOS \
  -I$(FREERTOS_DIR)/CMSIS_RTOS_V2 \
  -I$(FREERTOS_DIR)/portable/GCC/ARM_CM4F

# ---- flags ----------------------------------------------------------
CFLAGS  := $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) $(DBG) -std=gnu11 \
           -Wall -fdata-sections -ffunction-sections
ASFLAGS := $(MCU) $(OPT) $(DBG) -Wall -fdata-sections -ffunction-sections

LDSCRIPT := STM32F401RETX_FLASH.ld
LDFLAGS  := $(MCU) -T$(LDSCRIPT) -specs=nano.specs \
            -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections \
            -lc -lm -lnosys

# ---- objects --------------------------------------------------------
OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

# ---- rules ----------------------------------------------------------
all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin size

$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) -MMD -MP -MF"$(@:%.o=%.d)" $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile | $(BUILD_DIR)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(CP) -O binary -S $< $@

$(BUILD_DIR):
	mkdir -p $@

size: $(BUILD_DIR)/$(TARGET).elf
	@echo "--- size ($(if $(DEBUG),Debug -O0,Release -Os)) ---"
	@$(SZ) $<

# ---- host unit tests ------------------------------------------------
# The Kalman filter has no HAL, FreeRTOS or CMSIS dependency, so it
# compiles and runs natively. This is what lets CI check correctness
# rather than only that the firmware builds.
TEST_DIR    := tests
HOST_CC     := cc
HOST_CFLAGS := -std=c11 -Wall -Wextra -O1 -g -ICore/Inc

test: $(BUILD_DIR)/test_kalman
	@./$(BUILD_DIR)/test_kalman

$(BUILD_DIR)/test_kalman: $(TEST_DIR)/test_kalman.c Core/Src/kalman.c Core/Inc/kalman.h | $(BUILD_DIR)
	$(HOST_CC) $(HOST_CFLAGS) $(TEST_DIR)/test_kalman.c Core/Src/kalman.c -lm -o $@

clean:
	rm -rf $(BUILD_DIR)

-include $(wildcard $(BUILD_DIR)/*.d)

.PHONY: all clean size test
