# Cross-compilation for Luckfox Pico Zero (RV1106, Cortex-A7, uClibc)
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(LUCKFOX_SDK ${CMAKE_CURRENT_LIST_DIR}/../../../../luckfox-pico)
set(TOOLCHAIN_DIR ${LUCKFOX_SDK}/tools/linux/toolchain/arm-rockchip830-linux-uclibcgnueabihf)
set(TOOLCHAIN_PREFIX ${TOOLCHAIN_DIR}/bin/arm-rockchip830-linux-uclibcgnueabihf-)

set(CMAKE_C_COMPILER   ${TOOLCHAIN_PREFIX}gcc)
set(CMAKE_CXX_COMPILER ${TOOLCHAIN_PREFIX}g++)
set(CMAKE_SYSROOT ${TOOLCHAIN_DIR}/arm-rockchip830-linux-uclibcgnueabihf/sysroot)

# Cortex-A7 with NEON
set(CMAKE_C_FLAGS_INIT   "-mcpu=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard")
set(CMAKE_CXX_FLAGS_INIT "-mcpu=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
