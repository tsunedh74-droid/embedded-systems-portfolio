cmake_minimum_required(VERSION 3.20)
project(bms_firmware C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Toolchain: arm-none-eabi-gcc (set via CMAKE_TOOLCHAIN_FILE)
# cmake -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake \
#       -DCMAKE_BUILD_TYPE=Release ..

set(MCU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")

set(CMAKE_C_FLAGS "${MCU_FLAGS} -Wall -Wextra -Werror \
    -ffunction-sections -fdata-sections -fstack-usage \
    --specs=nano.specs")

set(CMAKE_EXE_LINKER_FLAGS "${MCU_FLAGS} \
    -Wl,--gc-sections \
    -Wl,-Map=${PROJECT_NAME}.map \
    -T${CMAKE_SOURCE_DIR}/linker/STM32G431CBUx_FLASH.ld")

# FreeRTOS kernel (assumes git submodule at vendor/FreeRTOS-Kernel)
set(FREERTOS_PORT GCC_ARM_CM4F CACHE STRING "FreeRTOS port")
add_subdirectory(vendor/FreeRTOS-Kernel)

# HAL (assumes STM32CubeG4 at vendor/STM32CubeG4)
file(GLOB HAL_SRCS
    vendor/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/*.c)

add_executable(${PROJECT_NAME}
    src/bms_main.c
    src/bms_coulomb.c
    src/bms_canfd.c
    src/bsp.c           # board-specific peripheral init
    ${HAL_SRCS}
)

target_include_directories(${PROJECT_NAME} PRIVATE
    firmware/include
    vendor/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Inc
    vendor/STM32CubeG4/Drivers/CMSIS/Device/ST/STM32G4xx/Include
    vendor/STM32CubeG4/Drivers/CMSIS/Include
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    STM32G431xx
    USE_HAL_DRIVER
    HSE_VALUE=8000000U
)

target_link_libraries(${PROJECT_NAME} freertos_kernel)

# Generate .bin and .hex for flashing
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND arm-none-eabi-objcopy -O ihex $<TARGET_FILE:${PROJECT_NAME}>
            ${PROJECT_NAME}.hex
    COMMAND arm-none-eabi-objcopy -O binary $<TARGET_FILE:${PROJECT_NAME}>
            ${PROJECT_NAME}.bin
    COMMAND arm-none-eabi-size $<TARGET_FILE:${PROJECT_NAME}>
    COMMENT "Post-build: generating .hex, .bin, printing size"
)
