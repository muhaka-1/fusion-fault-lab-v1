# M17: cross-compile for QNX SDP 8.0 on 64-bit ARM (Raspberry Pi 4), with qcc.
# First load the SDP environment, which sets QNX_HOST and QNX_TARGET and puts qcc on the PATH:
#   source ~/qnx800/qnxsdp-env.sh
#   cmake -S target -B build-qnx -DCMAKE_TOOLCHAIN_FILE=$PWD/target/cmake/qnx800-aarch64le.cmake
#   cmake --build build-qnx
# The binaries (build-qnx/cluster_core, nav, display_term, unit_tests) are copied to the Pi with
# scripts/pi/deploy.sh. See docs/qnx_pi.md.
if(NOT DEFINED ENV{QNX_TARGET} OR NOT DEFINED ENV{QNX_HOST})
  message(FATAL_ERROR "QNX_TARGET/QNX_HOST are not set: run 'source <sdp>/qnxsdp-env.sh' first")
endif()
set(CMAKE_SYSTEM_NAME QNX)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(arch gcc_ntoaarch64le)
set(CMAKE_C_COMPILER qcc)
set(CMAKE_C_COMPILER_TARGET ${arch})
set(CMAKE_SYSROOT $ENV{QNX_TARGET})
set(CMAKE_FIND_ROOT_PATH $ENV{QNX_TARGET} $ENV{QNX_TARGET}/aarch64le)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
