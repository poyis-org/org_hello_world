# Cross-compile for Cortex-M3 and run on QEMU's MPS2 AN385 board.
#   sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi qemu-system-arm
#   make MAVLINK_DIR=../c_library_v2
#   make run        (prints the pseudo-terminal that is "UART0"; debug text goes to uart1.log)
MAVLINK_DIR ?= ../c_library_v2
CC = arm-none-eabi-gcc
SIZE = arm-none-eabi-size
CPU = -mcpu=cortex-m3 -mthumb
CFLAGS = $(CPU) -Os -g -ffunction-sections -fdata-sections -Wall -Wno-address-of-packed-member
CPPFLAGS = -I.. -I$(MAVLINK_DIR)
LDFLAGS = $(CPU) -T mps2.ld -Wl,--gc-sections -Wl,-Map=$(basename $@).map --specs=nano.specs --specs=nosys.specs

all: component.elf hello_component.elf
	$(SIZE) $^

component.elf: ../component.c port_mps2.c startup_mps2.c mps2.ld
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ ../component.c port_mps2.c startup_mps2.c -lm

hello_component.elf: ../beginner/hello_component.c port_mps2.c startup_mps2.c mps2.ld
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ ../beginner/hello_component.c port_mps2.c startup_mps2.c

run: component.elf
	qemu-system-arm -M mps2-an385 -display none -monitor none -kernel component.elf \
	  -chardev pty,id=fc -serial chardev:fc -serial file:uart1.log

clean:
	rm -f *.elf *.map uart1.log
.PHONY: all run clean
