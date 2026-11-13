#!/bin/sh
# Runs on the QNX VM at boot when the image was built with --autotest
# (tools/qnx/vm-test.sh reads the console log between the markers).
P=/data/pin
export LD_LIBRARY_PATH=$P/lib:$LD_LIBRARY_PATH
cd $P
echo "=== qnx-pinocchio autotest: $(uname -a)"
[ -f $P/autotest.env ] && . $P/autotest.env

if [ -x $P/bin/pin-smoke ]; then
    echo "--- smoke: Panda arm"
    $P/bin/pin-smoke $P/models/example-robot-data/robots/panda_description/urdf/panda.urdf panda_hand
    echo "smoke exit $?"
fi

if [ -z "${SKIP_TESTS:-}" ] && ls $P/bin/test-cpp-* >/dev/null 2>&1; then
    echo "--- Pinocchio unit tests"
    pass=0; fail=0; failed=""
    for t in $P/bin/test-cpp-*; do
        n=${t##*/}
        case " ${ONLY_TESTS:-$n} " in *" $n "*) ;; *) continue ;; esac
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
echo "=== qnx-pinocchio autotest done"
