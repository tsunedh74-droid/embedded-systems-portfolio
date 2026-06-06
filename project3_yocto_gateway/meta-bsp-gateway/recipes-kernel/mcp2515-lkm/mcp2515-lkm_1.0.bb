# mcp2515-lkm_1.0.bb
# Yocto out-of-tree kernel module recipe
# Layer: meta-bsp-gateway

SUMMARY = "MCP2515 CAN Controller SPI Loadable Kernel Module"
LICENSE  = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://COPYING;md5=abc123"

inherit module

SRC_URI = "file://mcp2515_lkm.c \
           file://Makefile \
           file://mcp2515-overlay.dts"

S = "${WORKDIR}"

KERNEL_MODULE_AUTOLOAD += "mcp2515_lkm"
KERNEL_MODULE_PROBECONF += "mcp2515_lkm"

do_install_append() {
    # Install DT overlay for RPI4
    install -d ${D}/boot/overlays
    install -m 0644 ${B}/mcp2515-overlay.dtbo ${D}/boot/overlays/
}
