#!/usr/bin/env python3
"""Record a scripted run of the live demo into viewer/recording.json, for the
public website (which has no QNX machine behind it).

Needs the demo VM running (tools/qnx/vm-image.sh --demo; tools/qnx/vm-run.sh).
It presses the same buttons a person would, through /api/..., and saves every
update the QNX side streams (/events) exactly as it arrives. Nothing is edited
or invented: the viewer plays the frames back with the captions below.

    .venv/bin/python tools/record-demo.py [http://localhost:8090]
"""
import json
import sys
import threading
import time
import urllib.request

BASE = sys.argv[1] if len(sys.argv) > 1 else "http://localhost:8090"

# (seconds from start, API call or None, caption shown from then on)
SCRIPT = [
    (0, "mode?rt", "Real-time controller, nothing else running. Torque commands every 1.000 ms."),
    (12, "load?on", "Other software starts: 4 busy threads at the ordinary priority 10."),
    (14, None, "The real-time controller (priority 50) pre-empts them. The arm doesn't notice."),
    (26, "mode?naive", "Same controller code, now at priority 10, what an ordinary program gets."),
    (28, None, "It has to queue behind the busy threads. Commands arrive too late: the robot brakes."),
    (36, "reset", "Reset the robot. The ordinary controller still can't keep up, so it stops again."),
    (44, "mode?rt", "Back to real-time, with the busy software still running."),
    (45, "reset", "Reset: the controller picks the path up again and holds its 1 ms rhythm."),
    (60, "load?off", "Load off. End of the recording; it now loops."),
    (64, None, None),
]


def api(path):
    urllib.request.urlopen(f"{BASE}/api/{path}", timeout=5).read()


frames, stop = [], threading.Event()


def listen():
    with urllib.request.urlopen(f"{BASE}/events", timeout=10) as r:
        event = None
        for raw in r:
            line = raw.decode().strip()
            if line.startswith("event:"):
                event = line[6:].strip()
            elif line.startswith("data:") and event == "state":
                frames.append(json.loads(line[5:]))
            if stop.is_set():
                return


def main():
    api("load?off")
    api("mode?rt")
    api("reset")
    time.sleep(4)  # let the arm settle on its path
    t = threading.Thread(target=listen, daemon=True)
    t.start()
    time.sleep(1)
    start, captions = time.time(), []
    for at, call, text in SCRIPT:
        time.sleep(max(0, start + at - time.time()))
        if call:
            api(call)
        if text is not None:  # timed by the newest frame from QNX, so it lines up exactly
            captions.append({"t": frames[-1]["t"] - frames[0]["t"], "text": text})
        print(f"{at:3d}s {call or '':12s} {text or 'end'}", flush=True)
    stop.set()
    t.join(timeout=3)
    api("load?off")
    t0 = frames[0]["t"]
    # pin-arm's counters run from when it started; count from the recording's start instead.
    for k in ("stops", "vm_pauses"):
        base = frames[0][k]
        for fr in frames:
            fr[k] -= base
    out = {"recorded": time.strftime("%d %b %Y"), "source": BASE,
           "note": "Frames as streamed by pin-arm on QNX 8.0 (only the stops and vm_pauses counters are "
                   "rebased to start at 0); captions mark the button presses.",
           "captions": captions,
           "frames": frames}
    with open("viewer/recording.json", "w") as f:
        json.dump(out, f, separators=(",", ":"))
    print(f"saved {len(frames)} frames, {frames[-1]['t'] - t0:.1f} s, to viewer/recording.json")


if __name__ == "__main__":
    main()
