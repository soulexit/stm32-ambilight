TARGET = ambilight
BUILD  = build

CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
SIZE    = arm-none-eabi-size

CFLAGS  = -mcpu=cortex-m3 -mthumb -Os -Wall -ffreestanding -ffunction-sections -fdata-sections -nostdlib
LDFLAGS = -T stm32f103c8.ld -Wl,--gc-sections -nostartfiles

SRCS = src/main.c src/usb_cdc.c src/startup.c
OBJS = $(patsubst src/%.c,$(BUILD)/%.o,$(SRCS))

SERIAL_PORT ?= /dev/ttyUSB0

all: $(BUILD)/$(TARGET).bin

$(BUILD)/%.o: src/%.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(CFLAGS) $(LDFLAGS) $^ -o $@
	$(SIZE) $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@
	@echo "Built: $@ ($$(stat -c%s $@) bytes)"

$(BUILD):
	mkdir -p $(BUILD)

flash: $(BUILD)/$(TARGET).bin
	stm32flash -w $< -v -g 0x0 $(SERIAL_PORT)

read-info:
	stm32flash $(SERIAL_PORT)

clean:
	rm -rf $(BUILD)

.PHONY: all flash read-info clean
