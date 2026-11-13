#!/usr/bin/env bash
# Collect everything the QNX VM needs into build/target (copied to /data/pin):
#   lib/     Pinocchio and its dependencies (stripped, real files under their sonames)
#   bin/     our programs and, when built, Pinocchio's unit tests
#   models/  robot descriptions for the tests and demos (URDF/SRDF/XML, no meshes)
#   autorun.sh
#   www/     the 3D viewer (viewer/) and the Panda's meshes, served by pin-arm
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
for p in "$ROOT"/build/apps/pin-* ; do [ -x "$p" ] && cp "$p" "$T/bin/"; done
if [ -d "$ROOT/build/pinocchio/unittest" ]; then
    find "$ROOT/build/pinocchio/unittest" -type f -name 'pinocchio-test-cpp-*' -perm -u+x -exec cp {} "$T/bin/" \;
    # Test-only robot files (the tests read $PINOCCHIO_MODEL_DIR/../unittest/models).
    mkdir -p "$T/unittest" && cp -r "$ROOT/sources/pinocchio-3.9.0/unittest/models" "$T/unittest/"
    # The serialization tests write to a folder fixed at build time; autorun.sh links it.
    grep -o 'TEST_SERIALIZATION_FOLDER=[^ ]*' "$ROOT/build/pinocchio/build.ninja" | head -1 \
        | sed 's/.*=\\*"\(.*\)\\*"$/\1/; s/\\//g; s/"//g' > "$T/serialization-folder.txt"
fi
"$STRIP" "$T"/bin/* 2>/dev/null || true
# Models, without the 3D meshes (the tests and the controller don't need them).
rsync -a --exclude '*.stl' --exclude '*.STL' --exclude '*.dae' --exclude '*.obj' --exclude '*.png' \
      --exclude '*.jpg' --exclude '*.ply' --exclude '.git*' \
      "$ROOT/sources/pinocchio-3.9.0/models/" "$T/models/"
cp "$ROOT/tools/qnx/autorun.sh" "$T/autorun.sh"
# The 3D viewer, served by pin-arm: the page plus the Panda's URDF and visual meshes.
PANDA=models/example-robot-data/robots/panda_description
mkdir -p "$T/www/$PANDA/meshes"
cp "$ROOT"/viewer/index.html "$ROOT"/viewer/app.js "$ROOT"/viewer/style.css "$T/www/"
cp -r "$ROOT/sources/pinocchio-3.9.0/$PANDA/urdf" "$T/www/$PANDA/"
cp -r "$ROOT/sources/pinocchio-3.9.0/$PANDA/meshes/visual" "$T/www/$PANDA/meshes/"
# Reference values for the strtod probe (src/probes/strtod_roundtrip.cpp).
"$ROOT/.venv/bin/python" "$ROOT/tools/strtod_ref.py" 100000 > "$T/strtod-ref.txt"
echo "target tree: $(du -sh "$T" | cut -f1), $(ls "$T/lib" | wc -l) libs, $(ls "$T/bin" | wc -l) programs"
