#!/usr/bin/env bash
# Boot the demo VM (after tools/qnx/vm-image.sh --demo) with networking, so a
# browser on this PC can reach the arm demo at http://localhost:${PORT:-8090}/
# QEMU's user-mode network: no sudo, and the VM is only reachable from this PC.
# The QNX console is saved to build/vm-run/console.log. Stop with Ctrl+C.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
VM=${QNX_PIN_VM:-$HOME/qnxvm-pin}
RUN=$ROOT/build/vm-run
PORT=${PORT:-8090}
mkdir -p "$RUN"
KVM=(--cpu max); [ -w /dev/kvm ] && KVM=(--enable-kvm --cpu host)
cd "$VM"
echo "booting QNX; the demo will be at http://localhost:$PORT/ in about 15 s"
exec qemu-system-x86_64 -smp 2 "${KVM[@]}" -m 1G \
    -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 -kernel output/ifs.bin \
    -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-pci,rng=rng0 \
    -netdev user,id=net0,hostfwd=tcp:127.0.0.1:$PORT-:8080 \
    -device virtio-net-pci,netdev=net0,mac=52:54:00:23:65:46 \
    -display none -monitor none -serial file:"$RUN/console.log" -no-reboot
