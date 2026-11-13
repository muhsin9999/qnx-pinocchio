# CMake toolchain for QNX SDP 8.0, x86_64 target (the QEMU VM).
# Same compiler drivers and flags as QNX's own ports (qnx-ports/build-files).
# Needs the SDP environment: source ~/qnx800/qnxsdp-env.sh
#   cmake -DCMAKE_TOOLCHAIN_FILE=cmake/qnx-x86_64.cmake ...
if("$ENV{QNX_HOST}" STREQUAL "" OR "$ENV{QNX_TARGET}" STREQUAL "")
  message(FATAL_ERROR "QNX_HOST/QNX_TARGET not set: source ~/qnx800/qnxsdp-env.sh first")
endif()
set(QNX_HOST "$ENV{QNX_HOST}")
set(QNX_TARGET "$ENV{QNX_TARGET}")

set(QNX TRUE)
set(CMAKE_SYSTEM_NAME QNX)
set(CMAKE_SYSTEM_VERSION 8.0.0)
set(CMAKE_SYSTEM_PROCESSOR x86_64)

set(CMAKE_C_COMPILER ${QNX_HOST}/usr/bin/qcc)
set(CMAKE_CXX_COMPILER ${QNX_HOST}/usr/bin/q++)
set(CMAKE_AR ${QNX_HOST}/usr/bin/ntox86_64-ar CACHE FILEPATH "archiver")
set(CMAKE_RANLIB ${QNX_HOST}/usr/bin/ntox86_64-ranlib CACHE FILEPATH "ranlib")
set(CMAKE_STRIP ${QNX_HOST}/usr/bin/ntox86_64-strip CACHE FILEPATH "strip")

set(CMAKE_C_FLAGS_INIT "-Vgcc_ntox86_64")
# QNX pairs GCC with LLVM's libc++. Boost.Asio assumes GCC means libstdc++ and, in
# C++14 mode, includes <experimental/string_view>, which QNX's libc++ doesn't ship.
# Pinocchio's serialization includes Asio and Pinocchio builds as C++14 by default.
set(CMAKE_CXX_FLAGS_INIT "-Vgcc_ntox86_64 -DBOOST_ASIO_DISABLE_STD_EXPERIMENTAL_STRING_VIEW")
# Our cross-built dependencies live in stage/x86_64 (see tools/build-deps.sh).
get_filename_component(QNXPIN_STAGE "${CMAKE_CURRENT_LIST_DIR}/../stage/x86_64" ABSOLUTE)

# QNX keeps sockets out of libc (Boost and urdfdom pull it in indirectly).
# -rpath-link lets the linker find libraries' own dependencies (urdfdom needs
# tinyxml2 and console_bridge) in the staging folder; it adds nothing to the binary.
set(CMAKE_EXE_LINKER_FLAGS_INIT "-Vgcc_ntox86_64 -lsocket -Wl,-rpath-link,${QNXPIN_STAGE}/lib")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "-Vgcc_ntox86_64 -lsocket -Wl,-rpath-link,${QNXPIN_STAGE}/lib")
set(CMAKE_FIND_ROOT_PATH ${QNX_TARGET} ${QNX_TARGET}/x86_64 ${QNXPIN_STAGE})
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
