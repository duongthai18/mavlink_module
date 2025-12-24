# Kernel module configuration
ccflags-y := -I$(src)
obj-m += mavlink_ldisc.o

# Kernel build directory
KDIR := /lib/modules/$(shell uname -r)/build
PWD := $(shell pwd)

# Default target - build both kernel module and user application
all: module activator

# Build kernel module
module:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

# Build activator application
activator: activator.c
	gcc -Wall -O2 activator.c -o activator

# Install module (requires root)
install: module
	sudo insmod mavlink_ldisc.ko
	@echo "Module loaded. Check with: lsmod | grep mavlink"

# Uninstall module
uninstall:
	-sudo rmmod mavlink_ldisc
	@echo "Module unloaded"

# Clean all build artifacts
clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f activator
	rm -f *.o *.ko *.mod.* *.symvers *.order .*.cmd
	rm -rf .tmp_versions

# Show kernel messages related to our driver
dmesg:
	dmesg | grep -i mavlink | tail -20

# Test the module
test: all install
	@echo "Running activator..."
	sudo ./activator

# Show status
status:
	@echo "=== Module Status ==="
	@lsmod | grep mavlink || echo "Module not loaded"
	@echo ""
	@echo "=== Available Serial Ports ==="
	@ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "No USB serial devices found"
	@echo ""
	@echo "=== Proc Info ==="
	@cat /proc/mavlink_info 2>/dev/null || echo "Driver not active"

# Help
help:
	@echo "MAVLink Kernel Driver - Makefile"
	@echo ""
	@echo "Usage:"
	@echo "  make          - Build module and activator"
	@echo "  make module   - Build kernel module only"
	@echo "  make activator - Build activator only"
	@echo "  make install  - Load kernel module"
	@echo "  make uninstall - Unload kernel module"
	@echo "  make test     - Build, install and run"
	@echo "  make clean    - Remove all build files"
	@echo "  make dmesg    - Show kernel messages"
	@echo "  make status   - Show current status"
	@echo ""
	@echo "Manual steps:"
	@echo "  1. make"
	@echo "  2. sudo insmod mavlink_ldisc.ko"
	@echo "  3. sudo ./activator"
	@echo "  4. cat /proc/mavlink_info"

.PHONY: all module activator install uninstall clean dmesg test status help