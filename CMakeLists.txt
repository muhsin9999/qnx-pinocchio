# Our programs that use Pinocchio on QNX (Pinocchio itself is built by tools/build-pinocchio.sh).
#   cmake -S . -B build/apps -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/qnx-x86_64.cmake && cmake --build build/apps
cmake_minimum_required(VERSION 3.22)
project(qnx-pinocchio-apps C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(pinocchio 3.9 REQUIRED CONFIG)

add_executable(pin-smoke src/pin_smoke.cpp)
target_link_libraries(pin-smoke PRIVATE pinocchio::pinocchio)

# The arm demo: a simulated Panda and its 1 kHz controller (see src/arm/pin_arm.cpp).
add_library(arm STATIC src/arm/arm.cpp src/arm/rt.cpp src/telemetry/sse.c)
target_include_directories(arm PUBLIC src)
target_link_libraries(arm PUBLIC pinocchio::pinocchio)
add_executable(pin-arm src/arm/pin_arm.cpp)
target_link_libraries(pin-arm PRIVATE arm)
add_executable(pin-arm-sim src/arm/arm_sim.cpp)
target_link_libraries(pin-arm-sim PRIVATE arm)
add_executable(pin-hog src/arm/hog.c)

# Probes for the QNX strtod finding (see results/2026-11-13-strtod.log).
add_executable(pin-probe-parse src/probes/parse_double.cpp)
target_link_libraries(pin-probe-parse PRIVATE pinocchio::pinocchio)
add_executable(pin-probe-strtod src/probes/strtod_roundtrip.cpp)
