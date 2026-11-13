#!/usr/bin/env bash
# Boot the test VM headless, let autorun.sh run, print its output and save it.
#   tools/qnx/vm-test.sh        (after tools/qnx/vm-image.sh --autotest)
# No networking and no sudo needed. Output: build/vm-run/console.log
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
VM=${QNX_PIN_VM:-$HOME/qnxvm-pin}
RUN=$ROOT/build/vm-run
rm -rf "$RUN"; mkdir -p "$RUN"
KVM=(--cpu max); [ -w /dev/kvm ] && KVM=(--enable-kvm --cpu host)
cd "$VM"
qemu-system-x86_64 -smp 2 "${KVM[@]}" ${QEMU_EXTRA:-} -m 1G \
    -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 -kernel output/ifs.bin \
    -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-pci,rng=rng0 \
    -display none -monitor none -serial file:"$RUN/console.log" -no-reboot &
QEMU=$!
for _ in $(seq "${VM_TIMEOUT:-600}"); do
    grep -q "=== qnx-pinocchio autotest done" "$RUN/console.log" 2>/dev/null && break
    kill -0 $QEMU 2>/dev/null || break
    sleep 1
done
kill $QEMU 2>/dev/null || true
wait $QEMU 2>/dev/null || true
sed -n '/=== qnx-pinocchio autotest:/,/=== qnx-pinocchio autotest done/p' "$RUN/console.log" | tr -d '\r'
grep -q "=== qnx-pinocchio autotest done" "$RUN/console.log"
