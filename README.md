<!-- ================================================================
     Embedded Systems Portfolio — Sumedh Thakre
     GitHub: https://github.com/tsunedh74-droid
     Email:  tsunedh74@gmail.com
     ================================================================ -->

# Embedded Systems Portfolio — Sumedh Thakre
> Production-grade embedded software projects spanning RTOS driver contribution,  
> edge-native BMS firmware, and custom Linux BSP with cloud telemetry.

---

## Project Overview

| # | Project | Stack | Target | Key Skill |
|---|---------|-------|--------|-----------|
| 1 | Zephyr INA226 Driver | C · Zephyr 3.x · I2C | Cortex-M | RTOS driver subsystem, DTS, upstream contribution |
| 2 | EV BMS Edge Controller | C · FreeRTOS · CAN-FD | STM32G431 | SOC/SOH algorithms, real-time task design, MQTT/TLS |
| 3 | Yocto BSP Gateway | C/C++ · Linux LKM · Yocto 4.0 | RPi4 (Cortex-A72) | End-to-end BSP, SPI LKM, MessagePack, AWS IoT |

---

## Project 1: Zephyr RTOS INA226 Sensor Driver

### What it is
A production-quality Zephyr RTOS sensor subsystem driver for the Texas Instruments INA226 bidirectional current and power monitor, structured for upstream mainline submission.

### File Structure
```
project1_zephyr_ina226/
├── drivers/sensor/ina226/
│   ├── ina226.c          ← Main driver (sensor_driver_api vtable)
│   ├── ina226.h          ← Private header
│   ├── CMakeLists.txt    ← Zephyr module build
│   └── Kconfig           ← CONFIG_INA226 symbol
└── dts/bindings/sensor/
    └── ti,ina226.yaml    ← DTS YAML binding with enum validation
```

### Build & Test
```bash
# Build with Zephyr west tool
west build -b nucleo_g474re samples/sensor/ina226 \
  -- -DCONFIG_INA226=y

# Run on native POSIX for unit tests
west build -b native_posix tests/drivers/sensor/ina226
west build -t run
```

### Key Design Decisions
- **Calibration in integer math**: CAL = 5120000 / (Current_LSB_µA × Rshunt_µΩ) computed in `uint64_t` — no FPU required (supports Cortex-M0)
- **Die ID verification**: Reads register 0xFF at init, rejects mismatched devices immediately
- **Multi-instance**: `DT_INST_FOREACH_STATUS_OKAY` macro handles N devices on N I2C buses
- **Runtime attr_set**: `SENSOR_ATTR_SAMPLING_FREQUENCY` maps Zephyr Hz to INA226 conversion time codes

### Upstream Submission Checklist
- [x] Apache-2.0 SPDX header
- [x] `DT_DRV_COMPAT` naming follows `ti_ina226` convention
- [x] YAML binding in `dts/bindings/sensor/`
- [x] Kconfig under `CONFIG_SENSOR` dependency tree
- [x] `POST_KERNEL` init priority
- [ ] ztest unit test suite (next step)
- [ ] west twister CI integration

---

## Project 2: EV Battery Management System Edge Controller

### What it is
A FreeRTOS-based firmware for a LiFePO4 Battery Management System on STM32G431, implementing hybrid Coulomb Counting + OCV correction for SOC/SOH, CAN-FD telemetry at 100 Hz, and AWS IoT Core MQTT at 1 Hz.

### File Structure
```
project2_bms/
├── CMakeLists.txt
└── firmware/
    ├── include/
    │   ├── bms_main.h      ← Types, constants, BSP stubs
    │   ├── bms_coulomb.h   ← CC_Context_t, SOC/SOH API
    │   ├── bms_canfd.h     ← CANFD_Frame_t, PDU builders
    │   └── bms_fault.h     ← Atomic fault flag manager
    └── src/
        ├── bms_main.c      ← FreeRTOS task creation + main()
        ├── bms_coulomb.c   ← Coulomb counter + OCV LUT
        └── bms_canfd.c     ← STM32 FDCAN HAL + PDU framing
```

### Build
```bash
# Requires arm-none-eabi-gcc toolchain
mkdir build && cd build
cmake -DCMAKE_TOOLCHAIN_FILE=../cmake/arm-none-eabi.cmake \
      -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc)

# Flash via OpenOCD
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
  -c "program bms_firmware.hex verify reset exit"
```

### SOC/SOH Algorithm Summary
```
SOC(t) = SOC(t-1) - (I_avg_ma × dt_h) / Q_measured_ah × 100

OCV correction (triggered when |I| < 50 mA for 30s):
  α = 0.8 if |ΔSOC| > 10%, else 0.3
  SOC_corrected = SOC + α × (SOC_OCV - SOC_CC)

SOH = Q_measured / Q_nominal × 100
  Q_measured updated via EMA (α=0.1) after each full cycle
```

### CAN-FD PDU Layout
| PDU ID | DLC | Content |
|--------|-----|---------|
| 0x600 | 12B | Pack voltage (×100, BE u16) + 4× cell_mv + SOC% |
| 0x601 | 8B  | Pack current (s16) + temp (offset 40°C) + SOH + ts |
| 0x602 | 4B  | Fault bitmask (event-triggered, u32 BE) |

---

## Project 3: Yocto BSP Telemetry Gateway

### What it is
A custom minimal Linux distribution (Yocto Kirkstone) for RPi4 with an out-of-tree MCP2515 SPI CAN controller Loadable Kernel Module and a C++17 telemetry gateway that reads CAN frames, encodes with MessagePack, and publishes to AWS IoT Core over MQTT/TLS.

### File Structure
```
project3_yocto_gateway/
├── lkm/
│   ├── mcp2515_lkm.c         ← Linux kernel module (SPI + kfifo + cdev + netdev)
│   ├── Makefile               ← Out-of-tree build, supports cross-compile
│   └── mcp2515-overlay.dts   ← RPi4 device tree overlay
├── app/
│   ├── telemetry_gateway.cpp  ← C++17 app (batch + MessagePack + AWS IoT)
│   └── CMakeLists.txt
└── meta-bsp-gateway/
    ├── conf/layer.conf
    ├── recipes-kernel/mcp2515-lkm/mcp2515-lkm_1.0.bb
    └── recipes-app/telemetry-gateway/telemetry-gateway_1.0.bb
```

### LKM Build
```bash
# Native (on RPi4)
cd lkm && make KERNEL_SRC=/lib/modules/$(uname -r)/build

# Cross-compile (with Yocto SDK)
source /opt/poky/kirkstone/environment-setup-cortexa72-poky-linux
make KERNEL_SRC=/path/to/rpi4-kernel ARCH=arm64 \
     CROSS_COMPILE=aarch64-poky-linux-

# Load
sudo insmod mcp2515_lkm.ko
ls /dev/cantelemetry0    # char device
ip link show canX        # SocketCAN interface
```

### App Build (with Yocto SDK)
```bash
source /opt/poky/kirkstone/environment-setup-cortexa72-poky-linux
cd app && mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc)
```

### Yocto Image Build
```bash
# In your Yocto build directory
bitbake-layers add-layer ../project3_yocto_gateway/meta-bsp-gateway
echo 'IMAGE_INSTALL:append = " mcp2515-lkm telemetry-gateway"' \
  >> conf/local.conf
bitbake bsp-gateway-image

# Flash to SD card
dd if=tmp/deploy/images/raspberrypi4-64/bsp-gateway-image-raspberrypi4-64.wic \
   of=/dev/sdX bs=4M status=progress
```

### MessagePack vs JSON Payload Comparison
| Metric | JSON | MessagePack | Saving |
|--------|------|-------------|--------|
| 10-frame batch | ~260 B | ~115 B | 56% |
| MQTT msgs/sec @ 100 Hz CAN | 100 | 10 | 10× reduction |
| AWS IoT Core cost (1M msgs) | $1.00 | $0.10 | 90% |

---

## Research Paper

See `research_paper.md` for the full peer-review-style technical paper covering:
- Mathematical derivation of INA226 calibration register
- SOC/SOH algorithm design rationale vs EKF alternatives
- LKM IRQ split-half design and kfifo sizing analysis
- MessagePack vs JSON payload analysis
- Security architecture (mTLS, HSM provisioning)
- 8 academic and industry references

---

## Relevance to Target Roles

| Skill Demonstrated | Project | Applicable Role |
|-------------------|---------|-----------------|
| Zephyr RTOS driver contribution | P1 | IoT firmware, AUTOSAR-adjacent |
| Open-source upstream workflow | P1 | Any embedded Linux / RTOS role |
| Real-time task design (FreeRTOS) | P2 | Automotive ECU, industrial |
| CAN/CAN-FD protocol stack | P2 | Automotive (BMW, Mercedes, MOIA) |
| SOC/SOH battery algorithms | P2 | EV, energy storage |
| MQTT/TLS cloud integration | P2, P3 | IoT edge, fleet management |
| Linux kernel module authoring | P3 | BSP engineer, platform SW |
| Yocto custom layer + image | P3 | BSP lead, senior embedded |
| MessagePack serialization | P3 | Edge data pipeline |
| End-to-end system ownership | P3 | Senior / staff engineer |

---

## Author
**Sumedh Thakre** — Senior Embedded Software Engineer  
4+ years: Linux kernel driver development, BSP bring-up, automotive infotainment  
Target: Senior embedded/Linux roles in Europe (Germany) and India  
EU Blue Card sponsorship required for relocation

---

## Contact
**Email:** tsunedh74@gmail.com  
**GitHub:** https://github.com/tsunedh74-droid
