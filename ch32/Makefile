# IvyMouse CH32V307 USB High-Speed dongle
# Build: make CROSS=<path-to>/riscv-none-elf-   -> build/ivymouse_ch32.hex / .bin
CROSS ?= riscv-none-elf-
CC := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
SIZE := $(CROSS)size

NAME := ivymouse_ch32
BUILD := build

ARCH := -march=rv32imafc_zicsr_zifencei -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore
CFLAGS := $(ARCH) -Os -g -std=gnu11 -Wall -Wno-unused-variable -fmessage-length=0 \
	-fsigned-char -ffunction-sections -fdata-sections -fno-common \
	-Iapp -Isdk/Core -Isdk/Debug -Isdk/Peripheral/inc
LDFLAGS := $(ARCH) -T sdk/Ld/Link.ld -nostartfiles -Xlinker --gc-sections \
	-Wl,-Map,$(BUILD)/$(NAME).map --specs=nano.specs --specs=nosys.specs -lm

SRCS := $(wildcard app/*.c) sdk/Core/core_riscv.c sdk/Debug/debug.c \
	$(wildcard sdk/Peripheral/src/*.c)
ASRCS := sdk/Startup/startup_ch32v30x_D8C.S
OBJS := $(SRCS:%.c=$(BUILD)/%.o) $(ASRCS:%.S=$(BUILD)/%.o)

all: $(BUILD)/$(NAME).hex $(BUILD)/$(NAME).bin

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.S
	@mkdir -p $(dir $@)
	$(CC) $(ARCH) -x assembler-with-cpp -c $< -o $@

$(BUILD)/$(NAME).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD)/$(NAME).hex: $(BUILD)/$(NAME).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/$(NAME).bin: $(BUILD)/$(NAME).elf
	$(OBJCOPY) -O binary $< $@

clean:
	rm -rf $(BUILD)

.PHONY: all clean
