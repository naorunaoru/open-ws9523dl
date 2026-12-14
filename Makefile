TARGET   := ws9523dl_rx
BUILD    := build

CC       := arm-none-eabi-gcc
OBJCOPY  := arm-none-eabi-objcopy
OBJDUMP  := arm-none-eabi-objdump
SIZE     := arm-none-eabi-size
HOST_CC  ?= cc

UNAME_S  := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
SIM_LIB   := $(BUILD)/libm052_sim.dylib
SIM_FLAGS := -dynamiclib
else
SIM_LIB   := $(BUILD)/libm052_sim.so
SIM_FLAGS := -shared -fPIC
endif

SRCS     := startup_m052.c board.c a7137.c audio_i2s.c protocol.c main.c
OBJS     := $(patsubst %.c,$(BUILD)/%.o,$(SRCS))

CFLAGS   := -mcpu=cortex-m0 -mthumb -Oz -flto -ffreestanding \
            -ffunction-sections -fdata-sections \
            -Wall -Wextra -Werror -std=gnu11 \
            -fno-common -fno-builtin \
            -I. -Icmsis

# Optional compile-time paired link IDs:
#   make CTRL_ID=0x91D37F56 AUDIO_ID=0x27DA7F56 DISC=0xABEF
ifneq ($(CTRL_ID),)
CFLAGS   += -DWS9523DL_CTRL_ID=$(CTRL_ID)u
endif
ifneq ($(AUDIO_ID),)
CFLAGS   += -DWS9523DL_AUDIO_ID=$(AUDIO_ID)u
endif
ifneq ($(DISC),)
CFLAGS   += -DWS9523DL_DISC=$(DISC)u
endif

LDFLAGS  := -mcpu=cortex-m0 -mthumb -Oz -flto \
            -T m052lbn.ld \
            -nostartfiles -nostdlib \
            -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map

.PHONY: all clean size sim test

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).lst size

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS) m052lbn.ld
	$(CC) $(LDFLAGS) $(OBJS) -lgcc -o $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/$(TARGET).lst: $(BUILD)/$(TARGET).elf
	$(OBJDUMP) -d -S $< > $@

size: $(BUILD)/$(TARGET).elf
	$(SIZE) $<
	@wc -c < $(BUILD)/$(TARGET).bin | awk '{printf "Binary image: %d / 8192 bytes (%.1f%% of APROM)\n", $$1, ($$1 * 100.0) / 8192.0}'

$(SIM_LIB): sim/m052_sim.c | $(BUILD)
	$(HOST_CC) -O3 -Wall -Wextra -Werror $(SIM_FLAGS) $< -o $@

sim: $(SIM_LIB)

test: all $(SIM_LIB)
	python3 emulate_fw.py

clean:
	rm -rf $(BUILD)
