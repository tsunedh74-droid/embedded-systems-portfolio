cmake_minimum_required(VERSION 3.20)
project(telemetry_gateway CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# When cross-compiling with Yocto SDK:
# source /path/to/yocto/sdk/environment-setup-cortexa72-poky-linux
# cmake -DCMAKE_BUILD_TYPE=Release ..

find_package(Threads REQUIRED)
find_package(OpenSSL REQUIRED)

# AWS IoT C++ SDK (v2) — expects it installed via Yocto recipe or CMake FetchContent
find_package(aws-crt-cpp QUIET)
if(NOT aws-crt-cpp_FOUND)
    include(FetchContent)
    FetchContent_Declare(aws-iot-sdk-cpp-v2
        GIT_REPOSITORY https://github.com/aws/aws-iot-device-sdk-cpp-v2.git
        GIT_TAG        main)
    FetchContent_MakeAvailable(aws-iot-sdk-cpp-v2)
endif()

# mpack — MessagePack C library (header-only amalgam)
# Place mpack.h + mpack.c in app/mpack/
add_library(mpack STATIC app/mpack/mpack.c)
target_include_directories(mpack PUBLIC app/mpack)
target_compile_definitions(mpack PUBLIC MPACK_EXTENSIONS=1)

add_executable(telemetry_gateway
    app/telemetry_gateway.cpp
)

target_include_directories(telemetry_gateway PRIVATE
    app/mpack
    ${OPENSSL_INCLUDE_DIR}
)

target_link_libraries(telemetry_gateway
    mpack
    IotSdk
    aws-crt-cpp
    OpenSSL::SSL
    OpenSSL::Crypto
    Threads::Threads
)

target_compile_options(telemetry_gateway PRIVATE
    -Wall -Wextra -Wpedantic
    -O2 -fstack-protector-strong
    -D_FORTIFY_SOURCE=2
)

install(TARGETS telemetry_gateway DESTINATION bin)
