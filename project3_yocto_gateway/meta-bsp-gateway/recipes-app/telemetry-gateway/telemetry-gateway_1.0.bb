# telemetry-gateway_1.0.bb
# Yocto recipe for the CAN Telemetry Gateway application
# Layer: meta-bsp-gateway
# Author: Sumedh Thakre
#
# Depends on: aws-iot-sdk-cpp, mpack, libssl

SUMMARY = "CAN Telemetry Gateway: LKM → MessagePack → AWS IoT Core"
DESCRIPTION = "\
  Reads CAN frames from the MCP2515 LKM character device, encodes them \
  using MessagePack, and publishes aggregated telemetry to AWS IoT Core \
  over MQTT/TLS."
HOMEPAGE = "https://github.com/sumedh/bsp-telemetry-gateway"
LICENSE  = "MIT"
LIC_FILES_CHKSUM = "file://LICENSE;md5=abc123"

DEPENDS = "aws-iot-sdk-cpp mpack openssl"

SRC_URI = "file://telemetry_gateway.cpp \
           file://CMakeLists.txt \
           file://aws-iot-config.json"

S = "${WORKDIR}"

inherit cmake

EXTRA_OECMAKE = "-DCMAKE_BUILD_TYPE=Release"

do_install() {
    install -d ${D}${bindir}
    install -m 0755 ${B}/telemetry_gateway ${D}${bindir}/

    install -d ${D}${sysconfdir}/aws-iot
    install -m 0600 ${S}/aws-iot-config.json ${D}${sysconfdir}/aws-iot/

    # systemd service
    install -d ${D}${systemd_unitdir}/system
    install -m 0644 ${S}/telemetry-gateway.service \
                    ${D}${systemd_unitdir}/system/
}

FILES_${PN} += "${systemd_unitdir}/system/telemetry-gateway.service"
SYSTEMD_SERVICE_${PN} = "telemetry-gateway.service"
SYSTEMD_AUTO_ENABLE = "enable"
