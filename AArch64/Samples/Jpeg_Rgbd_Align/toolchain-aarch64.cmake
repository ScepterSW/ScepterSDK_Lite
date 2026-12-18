set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
# convert to actual path
set(BUILD_CROSS_PATH "/code/share/rv1126b/pkg_build/prebuilts/gcc/linux-x86/aarch64/gcc-arm-13.0-2025.09-x86_64-aarch64-none-linux-gnu")
set(CMAKE_SYSROOT "${BUILD_CROSS_PATH}/aarch64-buildroot-linux-gnu/sysroot" CACHE PATH "Sysroot of the target, e.g. RV1126 SDK buildroot sysroot")

set(TOOLCHAIN_PREFIX "aarch64-linux" CACHE STRING "AArch64 cross toolchain binary prefix")

set(CMAKE_C_COMPILER "${BUILD_CROSS_PATH}/bin/${TOOLCHAIN_PREFIX}-gcc")
set(CMAKE_CXX_COMPILER "${BUILD_CROSS_PATH}/bin/${TOOLCHAIN_PREFIX}-g++")


set(CMAKE_FIND_ROOT_PATH ${CMAKE_SYSROOT})

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

