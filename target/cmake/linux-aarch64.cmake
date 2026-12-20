# M17: cross-compile for 64-bit ARM Linux (the Raspberry Pi 4's Cortex-A72), with a GNU toolchain.
# This is the stand-in for QNX that anyone can run: same CPU, same endianness, same 64-bit ABI.
#   sudo apt install gcc-aarch64-linux-gnu qemu-user
#   cmake -S target -B build-a64 -DCMAKE_TOOLCHAIN_FILE=$PWD/target/cmake/linux-aarch64.cmake
#   cmake --build build-a64 && ctest --test-dir build-a64 --output-on-failure   # runs under qemu
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(CMAKE_C_COMPILER aarch64-linux-gnu-gcc)
set(CMAKE_FIND_ROOT_PATH /usr/aarch64-linux-gnu)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
find_program(QEMU_AARCH64 qemu-aarch64)
if(QEMU_AARCH64)
  set(CMAKE_CROSSCOMPILING_EMULATOR ${QEMU_AARCH64} -L /usr/aarch64-linux-gnu)
endif()
