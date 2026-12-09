#!/usr/bin/env bash
# Cross-build Pinocchio for QNX 8.0 x86_64 against the dependencies in stage/x86_64
# (run tools/build-deps.sh first). Installs into stage/x86_64 too.
#
#   tools/build-pinocchio.sh              # library only
#   TESTS=1 tools/build-pinocchio.sh      # also Pinocchio's own unit tests (to run on QNX)
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
VER=${PINOCCHIO_VERSION:-3.9.0}
SRC=$ROOT/sources/pinocchio-$VER
BLD=$ROOT/build/pinocchio
STAGE=$ROOT/stage/x86_64
JOBS=${JOBS:-1}            # one Pinocchio translation unit can take up to ~3 GB of RAM
TESTS=${TESTS:-0}
export PATH="$ROOT/.venv/bin:$PATH"
[ -n "${QNX_HOST:-}" ] || source "${QNX_SDP:-$HOME/qnx800}/qnxsdp-env.sh" >/dev/null

if [ ! -d "$SRC" ]; then
  # The release tarball includes the jrl-cmakemodules submodule; a GitHub archive does not.
  tarball=$ROOT/sources/pinocchio-$VER.tar.gz
  [ -f "$tarball" ] || curl -fsSL --retry 3 -o "$tarball" \
    "https://github.com/stack-of-tasks/pinocchio/releases/download/v$VER/pinocchio-$VER.tar.gz"
  mkdir -p "$SRC" && tar -xf "$tarball" -C "$SRC" --strip-components=1
  base="pinocchio-$VER.tar.gz"
  if grep -q "  $base\$" "$ROOT/sources.lock" 2>/dev/null; then
    (cd "$ROOT/sources" && grep "  $base\$" "$ROOT/sources.lock" | sha256sum -c --quiet) \
      || { echo "checksum mismatch for $base (see sources.lock)" >&2; exit 1; }
  else
    (cd "$ROOT/sources" && sha256sum "$base") >> "$ROOT/sources.lock"
  fi
  # Apply our QNX patches, if any.
  for p in "$ROOT"/patches/pinocchio/*.patch; do
    [ -e "$p" ] || continue
    echo "patch: $(basename "$p")"; patch -d "$SRC" -p1 < "$p"
  done
fi

on() { [ "$1" = 1 ] && echo ON || echo OFF; }
# Tests read robot models at run time from this path on the QNX target
# (tools/qnx/vm-image.sh copies them there). Needs patches/pinocchio/0001.
TARGET_MODELS=${TARGET_MODELS:-/data/pin/models}
[ -f "$BLD/build.ninja" ] && [ -z "${RECONFIGURE:-}" ] || cmake -S "$SRC" -B "$BLD" -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE="$ROOT/cmake/qnx-x86_64.cmake" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$STAGE" -DCMAKE_PREFIX_PATH="$STAGE" \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
  -DBUILD_PYTHON_INTERFACE=OFF -DBUILD_WITH_URDF_SUPPORT=ON \
  -DBUILD_WITH_COLLISION_SUPPORT=OFF -DBUILD_WITH_SDF_SUPPORT=OFF \
  -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARK=OFF -DBUILD_TESTING="$(on "$TESTS")" \
  -DINSTALL_DOCUMENTATION=OFF -DBUILD_DOCUMENTATION=OFF \
  -DPINOCCHIO_MODEL_DIR="$TARGET_MODELS" \
  > "$BLD.configure.log" 2>&1 || { grep -B2 -A12 "CMake Error" "$BLD.configure.log" | head -60; exit 1; }
echo "configured; building with $JOBS jobs"
cmake --build "$BLD" -j "$JOBS" > "$BLD.build.log" 2>&1 \
  || { grep -m30 -E "error|Error" "$BLD.build.log"; exit 1; }
cmake --install "$BLD" > "$BLD.install.log" 2>&1
echo "ok: $(ls "$STAGE"/lib/libpinocchio*.so 2>/dev/null | xargs -n1 basename | tr '\n' ' ')"
