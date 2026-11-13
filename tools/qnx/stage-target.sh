#!/usr/bin/env bash
# Collect everything the QNX VM needs into build/target (copied to /data/pin):
#   lib/     Pinocchio and its dependencies (stripped, real files under their sonames)
#   bin/     our programs and, when built, Pinocchio's unit tests
#   models/  robot descriptions for the tests and demos (URDF/SRDF/XML, no meshes)
#   autorun.sh
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
T=$ROOT/build/target
STAGE=$ROOT/stage/x86_64
STRIP=${QNX_HOST:-$HOME/qnx800/host/linux/x86_64}/usr/bin/ntox86_64-strip
rm -rf "$T"; mkdir -p "$T/lib" "$T/bin" "$T/models"
# Libraries: one real file per soname.
for so in "$STAGE"/lib/*.so; do
    soname=$(readelf -d "$so" | sed -n 's/.*SONAME.*\[\(.*\)\]/\1/p')
    cp -L "$so" "$T/lib/${soname:-$(basename "$so")}"
done
"$STRIP" --strip-unneeded "$T"/lib/*.so*
# Programs.
for p in "$ROOT"/build/apps/pin-*; do [ -x "$p" ] && cp "$p" "$T/bin/"; done
if [ -d "$ROOT/build/pinocchio/unittest" ]; then
    find "$ROOT/build/pinocchio/unittest" -maxdepth 1 -type f -name 'test-cpp-*' -perm -u+x -exec cp {} "$T/bin/" \;
fi
"$STRIP" "$T"/bin/* 2>/dev/null || true
# Models, without the 3D meshes (the tests and the controller don't need them).
rsync -a --exclude '*.stl' --exclude '*.STL' --exclude '*.dae' --exclude '*.obj' --exclude '*.png' \
      --exclude '*.jpg' --exclude '*.ply' --exclude '.git*' \
      "$ROOT/sources/pinocchio-3.9.0/models/" "$T/models/"
cp "$ROOT/tools/qnx/autorun.sh" "$T/autorun.sh"
echo "target tree: $(du -sh "$T" | cut -f1), $(ls "$T/lib" | wc -l) libs, $(ls "$T/bin" | wc -l) programs"
