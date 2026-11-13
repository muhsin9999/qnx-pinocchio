#!/usr/bin/env bash
# Build the demo for Linux (this PC) against the pip "pin" package, to check
# the maths quickly before cross-building for QNX. Output: build/host/
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
P=$ROOT/.venv/lib/python3.14/site-packages/cmeel.prefix
mkdir -p "$ROOT/build/host"
CXX=(g++ -O2 -std=c++17 -DPINOCCHIO_ENABLE_TEMPLATE_INSTANTIATION -DPINOCCHIO_WITH_URDFDOM
     -DBOOST_MPL_LIMIT_LIST_SIZE=30 -DBOOST_MPL_LIMIT_VECTOR_SIZE=30
     -I"$P/include" -I"$ROOT/stage/x86_64/include/eigen3" -I"$ROOT/src")
LIBS=(-L"$P/lib" -Wl,-rpath,"$P/lib" -lpinocchio_parsers -lpinocchio_default -lpthread)
cd "$ROOT/build/host"
for f in "$@"; do
  case $f in
    arm.o) "${CXX[@]}" -c "$ROOT/src/arm/arm.cpp" -o arm.o ;;
    sim) "${CXX[@]}" "$ROOT/src/arm/arm_sim.cpp" arm.o -o pin-arm-sim "${LIBS[@]}" ;;
    arm) gcc -O2 -c "$ROOT/src/telemetry/sse.c" -o sse.o && "${CXX[@]}" -c "$ROOT/src/arm/rt.cpp" -o rt.o &&
         "${CXX[@]}" "$ROOT/src/arm/pin_arm.cpp" arm.o rt.o sse.o -o pin-arm "${LIBS[@]}" &&
         gcc -O2 "$ROOT/src/arm/hog.c" -o pin-hog -lpthread ;;
  esac
done
