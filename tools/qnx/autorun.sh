#!/bin/sh
# Runs on the QNX VM at boot when the image was built with --autotest
# (tools/qnx/vm-test.sh reads the console log between the markers).
P=/data/pin
export LD_LIBRARY_PATH=$P/lib:$LD_LIBRARY_PATH
cd $P
echo "=== qnx-pinocchio autotest: $(uname -a)"
[ -f $P/autotest.env ] && . $P/autotest.env
# STEPS picks what runs, comma-separated (default: everything except the arm experiment).
STEPS=" $(echo "${STEPS:-probes,smoke,tests}" | tr , " ") "
want() { case "$STEPS" in *" $1 "*) return 0 ;; esac; return 1; }

if want probes && [ -x $P/bin/pin-probe-parse ]; then
    echo "--- probe: text to double"
    $P/bin/pin-probe-parse
fi

if want probes && [ -x $P/bin/pin-probe-strtod -a -f $P/strtod-ref.txt ]; then
    echo "--- probe: strtod against correctly rounded values from Linux"
    $P/bin/pin-probe-strtod $P/strtod-ref.txt
fi

# Pinocchio's serialization tests write to a folder fixed at build time (a host path).
# A QNX path-manager link (ln -sP) puts that path in the namespace without touching the disk.
if [ -s $P/serialization-folder.txt ]; then
    mkdir -p /data/pin/serialization-data
    ln -sP /data/pin/serialization-data "$(cat $P/serialization-folder.txt)"
fi

if want smoke && [ -x $P/bin/pin-smoke ]; then
    echo "--- smoke: Panda arm"
    $P/bin/pin-smoke $P/models/example-robot-data/robots/panda_description/urdf/panda.urdf panda_hand
    echo "smoke exit $?"
fi

if want tests && ls $P/bin/pinocchio-test-cpp-* >/dev/null 2>&1; then
    echo "--- Pinocchio unit tests"
    pass=0; fail=0; failed=""
    for t in $P/bin/pinocchio-test-cpp-*; do
        n=${t##*/}
        case " $(echo "${ONLY_TESTS:-$n}" | tr , " ") " in *" $n "*) ;; *) continue ;; esac
        s=$(date +%s)
        $t --log_level=error --report_level=short > /tmp/$n.log 2>&1
        rc=$?
        e=$(( $(date +%s) - s ))
        if [ $rc -eq 0 ]; then
            pass=$((pass + 1)); echo "PASS $n ${e}s"
        else
            fail=$((fail + 1)); failed="$failed $n"; echo "FAIL $n rc=$rc ${e}s"
            tail -15 /tmp/$n.log | sed 's/^/    | /'
        fi
    done
    echo "PIN TESTS: $pass passed, $fail failed${failed:+ (failed:$failed)}"
fi
# The arm demo's experiment: rt / rt + load / naive / naive + load, ARM_SECS each.
if want arm && [ -x $P/bin/pin-arm ]; then
    echo "--- arm experiment"
    $P/bin/pin-arm -u $P/models/example-robot-data/robots/panda_description/urdf/panda.urdf \
        -x ${ARM_SECS:-20} -H $P/bin/pin-hog ${ARM_ARGS:-}
    echo "arm exit $?"
fi
echo "=== qnx-pinocchio autotest done"
