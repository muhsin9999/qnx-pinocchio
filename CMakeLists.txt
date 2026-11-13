# Our programs that use Pinocchio on QNX (Pinocchio itself is built by tools/build-pinocchio.sh).
#   cmake -S . -B build/apps -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/qnx-x86_64.cmake && cmake --build build/apps
cmake_minimum_required(VERSION 3.22)
project(qnx-pinocchio-apps CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(pinocchio 3.9 REQUIRED CONFIG)

add_executable(pin-smoke src/pin_smoke.cpp)
target_link_libraries(pin-smoke PRIVATE pinocchio::pinocchio)
