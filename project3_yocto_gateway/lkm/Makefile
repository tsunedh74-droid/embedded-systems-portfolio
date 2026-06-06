# Makefile — MCP2515 LKM out-of-tree build
# Usage:
#   make KERNEL_SRC=/lib/modules/$(uname -r)/build       # native build
#   make KERNEL_SRC=/path/to/rpi4-kernel ARCH=arm64 \
#        CROSS_COMPILE=aarch64-poky-linux-               # cross-build

obj-m += mcp2515_lkm.o

KERNEL_SRC ?= /lib/modules/$(shell uname -r)/build
PWD        := $(shell pwd)

# Device tree overlay
DTS_SRC = mcp2515-overlay.dts
DTBO    = mcp2515-overlay.dtbo

all: module dtbo

module:
	$(MAKE) -C $(KERNEL_SRC) M=$(PWD) \
	        ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE) \
	        modules

dtbo: $(DTS_SRC)
	dtc -@ -I dts -O dtb -o $(DTBO) $(DTS_SRC)

clean:
	$(MAKE) -C $(KERNEL_SRC) M=$(PWD) clean
	rm -f $(DTBO)

install: module dtbo
	$(MAKE) -C $(KERNEL_SRC) M=$(PWD) \
	        INSTALL_MOD_PATH=$(DESTDIR) \
	        modules_install
	install -d $(DESTDIR)/boot/overlays
	install -m 0644 $(DTBO) $(DESTDIR)/boot/overlays/

.PHONY: all module dtbo clean install
