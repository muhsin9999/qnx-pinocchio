#!/usr/bin/env bash
# Cross-build Pinocchio's dependencies for QNX 8.0 x86_64 into stage/x86_64.
# Versions match QNX's own ROS 2 Jazzy port (qnx-ports/aports) where it has them,
# so the result can sit next to QNX's ROS 2.
#
#   tools/build-deps.sh            # everything
#   tools/build-deps.sh urdfdom    # one package (and nothing else)
#
# Sources are downloaded once into sources/ (gitignored). Needs the QNX SDP
# environment, which this script sources from ~/qnx800 if it isn't set.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
SRC=$ROOT/sources
BLD=$ROOT/build/deps
STAGE=$ROOT/stage/x86_64
TC=$ROOT/cmake/qnx-x86_64.cmake
JOBS=${JOBS:-3}
export PATH="$ROOT/.venv/bin:$PATH"
[ -n "${QNX_HOST:-}" ] || source "${QNX_SDP:-$HOME/qnx800}/qnxsdp-env.sh" >/dev/null
mkdir -p "$SRC" "$BLD" "$STAGE"

# name | version | url (download checksums are recorded in sources.lock after the first fetch)
PKGS=(
  "eigen|3.4.0|https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz"
  "boost|1.89.0|https://github.com/boostorg/boost/releases/download/boost-1.89.0/boost-1.89.0-cmake.tar.xz"
  "console_bridge|1.0.2|https://github.com/ros/console_bridge/archive/refs/tags/1.0.2.tar.gz"
  "tinyxml2|11.0.0|https://github.com/leethomason/tinyxml2/archive/refs/tags/11.0.0.tar.gz"
  "urdfdom_headers|1.1.2|https://github.com/ros/urdfdom_headers/archive/refs/tags/1.1.2.tar.gz"
  "urdfdom|4.0.2|https://github.com/ros/urdfdom/archive/refs/tags/4.0.2.tar.gz"
)

# Verify a download against sources.lock; record it only if it isn't listed yet.
lock_check() {
  local f=$1 base; base=$(basename "$f")
  if grep -q "  $base\$" "$ROOT/sources.lock" 2>/dev/null; then
    (cd "$(dirname "$f")" && grep "  $base\$" "$ROOT/sources.lock" | sha256sum -c --quiet) \
      || { echo "checksum mismatch for $base (see sources.lock)" >&2; exit 1; }
  else
    (cd "$(dirname "$f")" && sha256sum "$base") >> "$ROOT/sources.lock"
  fi
}

fetch() {  # name version url -> prints the unpacked source dir
  local name=$1 ver=$2 url=$3 tarball dir
  tarball=$SRC/$name-$ver.tar.${url##*.tar.}
  dir=$SRC/$name-$ver
  if [ ! -d "$dir" ]; then
    [ -f "$tarball" ] || curl -fsSL --retry 3 -o "$tarball" "$url"
    mkdir -p "$dir" && tar -xf "$tarball" -C "$dir" --strip-components=1
    lock_check "$tarball"
  fi
  echo "$dir"
}

cmake_build() {  # name srcdir extra-cmake-args...
  local name=$1 src=$2; shift 2
  echo "=== $name"
  cmake -S "$src" -B "$BLD/$name" -G Ninja \
    -DCMAKE_TOOLCHAIN_FILE="$TC" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$STAGE" -DCMAKE_PREFIX_PATH="$STAGE" \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DBUILD_TESTING=OFF "$@" > "$BLD/$name.configure.log" 2>&1 \
    || { tail -30 "$BLD/$name.configure.log"; exit 1; }
  cmake --build "$BLD/$name" -j "$JOBS" > "$BLD/$name.build.log" 2>&1 \
    || { grep -m20 -E "error|Error" "$BLD/$name.build.log"; tail -15 "$BLD/$name.build.log"; exit 1; }
  cmake --install "$BLD/$name" > "$BLD/$name.install.log" 2>&1
  echo "    ok"
}

build_one() {
  local name=$1 ver=$2 url=$3 src
  src=$(fetch "$name" "$ver" "$url")
  case $name in
    eigen)
      cmake_build eigen "$src" -DEIGEN_BUILD_DOC=OFF -DEIGEN_BUILD_PKGCONFIG=ON -DEIGEN_TEST_CXX11=ON ;;
    boost)
      # Only what Pinocchio uses: compiled filesystem, serialization, graph, iostreams
      # and test (Boost.Test, for its unit tests); the rest are header-only.
      cmake_build boost "$src" -DBUILD_SHARED_LIBS=ON \
        -DBOOST_INCLUDE_LIBRARIES="filesystem;serialization;fusion;variant;optional;math;property_tree;foreach;mpl;algorithm;format;container;bind;logic;integer;multiprecision;asio;graph;iostreams;test" \
        -DBOOST_IOSTREAMS_ENABLE_ZLIB=OFF -DBOOST_IOSTREAMS_ENABLE_BZIP2=OFF \
        -DBOOST_IOSTREAMS_ENABLE_LZMA=OFF -DBOOST_IOSTREAMS_ENABLE_ZSTD=OFF ;;
    console_bridge|tinyxml2|urdfdom_headers)
      cmake_build "$name" "$src" -DBUILD_SHARED_LIBS=ON ;;
    urdfdom)
      cmake_build urdfdom "$src" -DBUILD_SHARED_LIBS=ON ;;
  esac
}

for p in "${PKGS[@]}"; do
  IFS='|' read -r name ver url <<< "$p"
  if [ $# -eq 0 ] || [[ " $* " == *" $name "* ]]; then build_one "$name" "$ver" "$url"; fi
done
echo "staged in $STAGE"
