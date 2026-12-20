# C target, built up module by module.
#   M7: E2E protection (CRC-8 + alive counter), the test framework, e2e_demo
#   M8: CAN message codecs (can_msg.c), can_vectors (reference frames for the Python contract test)
#   M9: cluster core, input rules R1-R5 and R10 (cluster_core.c), cluster_sim (timing diagram)
#   M10: ECU and nav supervision R6-R9, R11-R13
#   M11: the bus (UDP multicast), cluster_core and display_term as separate processes
#   M12: the EKF, chi-square gate and fault monitor in C (fc_nav), nav_replay for the parity test
#   M13: the nav node (nav_node.c) and the nav process on the bus
#   M17: --version / --prio, cycle timing of cluster_core, cross builds for QNX and Linux aarch64:
#          cmake -S target -B build-qnx -DCMAKE_TOOLCHAIN_FILE=$PWD/target/cmake/qnx800-aarch64le.cmake
#          cmake -S target -B build-a64 -DCMAKE_TOOLCHAIN_FILE=$PWD/target/cmake/linux-aarch64.cmake
cmake_minimum_required(VERSION 3.16)
project(fusion_target VERSION 1.0.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
# warnings are errors: the code must compile cleanly on gcc and clang (and QNX's qcc, which is gcc).
# -DWERROR=OFF is for a new compiler whose headers warn: fix the warnings, then turn it back on.
option(WERROR "Treat warnings as errors" ON)
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion)
if(WERROR)
  add_compile_options(-Werror)
endif()

option(SANITIZE "Build with address + undefined-behaviour sanitizers (Linux/macOS)" OFF)
if(SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

include_directories(include)

add_library(fc_common STATIC src/common/e2e.c src/common/can_msg.c src/common/canbus_wire.c src/common/cycle_stats.c)
target_link_libraries(fc_common m)          # lround, fmod

add_library(fc_core STATIC src/core/cluster_core.c)
target_link_libraries(fc_core fc_common)

add_library(fc_nav STATIC src/nav/ekf.c src/nav/chi2.c src/nav/monitor.c src/nav/nav_node.c)
target_link_libraries(fc_nav fc_common)

add_executable(e2e_demo tools/e2e_demo.c)
target_link_libraries(e2e_demo fc_common)

add_executable(can_vectors tools/can_vectors.c)
target_link_libraries(can_vectors fc_common)

add_executable(nav_replay tools/nav_replay.c)
target_link_libraries(nav_replay fc_nav)

add_executable(cluster_sim tools/cluster_sim.c)
target_link_libraries(cluster_sim fc_core)

add_executable(unit_tests tests/test_main.c tests/test_e2e.c tests/test_msg.c tests/test_core.c tests/test_nav.c tests/test_cycle.c)
target_link_libraries(unit_tests fc_core fc_nav)

# M11: everything that needs sockets and a monotonic clock (Linux, WSL, QNX; not MinGW)
if(NOT WIN32)
  find_package(Threads REQUIRED)             # pthread_setschedparam (rt.c); part of libc on QNX
  add_library(fc_posix STATIC src/common/canbus_udp.c src/common/clock.c src/common/rt.c)
  target_compile_definitions(fc_posix PRIVATE _POSIX_C_SOURCE=200809L)
  target_link_libraries(fc_posix fc_common Threads::Threads)
  if(QNX OR CMAKE_SYSTEM_NAME STREQUAL "QNX")
    target_link_libraries(fc_posix socket)
  endif()

  add_executable(cluster_core src/core/core_main.c)
  target_compile_definitions(cluster_core PRIVATE _POSIX_C_SOURCE=200809L)
  target_link_libraries(cluster_core fc_core fc_posix)

  add_executable(nav src/nav/nav_main.c)
  target_compile_definitions(nav PRIVATE _POSIX_C_SOURCE=200809L)
  target_link_libraries(nav fc_nav fc_posix)

  add_executable(display_term src/display/display_term.c)
  target_compile_definitions(display_term PRIVATE _POSIX_C_SOURCE=200809L)
  target_link_libraries(display_term fc_posix)
endif()

enable_testing()
# with a cross toolchain, CMAKE_CROSSCOMPILING_EMULATOR (e.g. qemu-aarch64) runs the tests
add_test(NAME unit_tests COMMAND unit_tests)
add_test(NAME can_vectors_match COMMAND ${CMAKE_COMMAND} -DEXE=$<TARGET_FILE:can_vectors>
         "-DEMU=${CMAKE_CROSSCOMPILING_EMULATOR}" -DREF=${CMAKE_CURRENT_SOURCE_DIR}/../tests/can_vectors.txt
         -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/compare_output.cmake)

install(TARGETS e2e_demo can_vectors nav_replay cluster_sim unit_tests RUNTIME DESTINATION bin)
if(NOT WIN32)
  install(TARGETS cluster_core nav display_term RUNTIME DESTINATION bin)
endif()
