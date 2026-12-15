# Pinocchio on QNX

[Pinocchio](https://github.com/stack-of-tasks/pinocchio) is the robot-dynamics library behind much of
today's robotics research and many ROS 2 controllers: given a robot's description, it computes how its
joints move it (kinematics) and which torques its motors need (dynamics), in microseconds.

This project ports Pinocchio 3.9.0 to **QNX 8.0** and uses it for a real-time demo: a Franka Panda arm,
simulated with its real masses and controlled 1,000 times a second, with both the robot and its controller
running on QNX.

Why it matters: QNX's own ROS 2 Jazzy control port builds `ros2_control` but skips the Pinocchio plugin
(`--packages-skip kinematics_interface_pinocchio` in qnx-ports/aports `extra/ros2-jazzy-control`). An early
Pinocchio was compiled with qcc back in 2015 ([stack-of-tasks/pinocchio#35](https://github.com/stack-of-tasks/pinocchio/pull/35));
today's Pinocchio 3 and its dependency chain needed the fixes below to build and pass its tests on QNX 8.0.

**Demo video (2:05):** [youtu.be/o9B7qiFxePg](https://youtu.be/o9B7qiFxePg) · **Live 3D replay:** [qnx-pinocchio.vercel.app](https://qnx-pinocchio.vercel.app) replays a recorded QNX run of the arm demo in 3D,
in your browser, with no QNX needed.

[![The viewer: a Franka Panda arm tracing a figure-eight, controlled 1,000 times a second on QNX 8.0](docs/viewer.png)](https://qnx-pinocchio.vercel.app)

> All numbers below come from a QNX 8.0 virtual machine (QEMU with KVM, 2 virtual CPUs) running inside WSL2
> on a Windows laptop. Logs are in [`results/`](results/).

## 1. The port

| | Result |
|---|---|
| Builds for QNX 8.0 (x86_64) | Pinocchio 3.9.0 core + URDF parser, and its dependencies: Eigen 3.4.0, Boost 1.89.0, urdfdom 4.0.2, urdfdom_headers 1.1.2, console_bridge 1.0.2, tinyxml2 11.0.0 |
| Same answers as Linux | Panda arm: inverse dynamics, forward dynamics and gripper position agree with the official Linux build to **4.3e-14** (relative). [`results/2026-11-13-smoke-panda.log`](results/2026-11-13-smoke-panda.log) |
| Speed | Inverse dynamics (RNEA) for the 9-joint Panda: **1.6 µs** per call on QNX |
| Pinocchio's own unit tests | **78 of 81** test programs pass on QNX. [`results/2026-11-13-unit-tests.log`](results/2026-11-13-unit-tests.log) |

The 3 failures, each traced to its cause:

- **serialization** (328 of 1,122 checks) and **mjcf** (4 of 270 checks): QNX's `strtod` (text to number) is not correctly
  rounded. Against 300,000 numbers with known correct answers, **28.5%** came back 1 to 4 units in the last
  place off; for example "2.4" reads as 2.4000000000000004. Linux gets all of them right. Numbers saved as
  text therefore don't read back exactly, which is what these tests check.
  [`results/2026-11-13-strtod.log`](results/2026-11-13-strtod.log), probe: [`src/probes/strtod_roundtrip.cpp`](src/probes/strtod_roundtrip.cpp)
- **eigenvalues** (1 of 3,001 checks): the test uses random matrices and fails for some random seeds on
  Linux too (5 of 200 seeds), so it's not a QNX problem. Probe: [`src/probes/eig_seeds.cpp`](src/probes/eig_seeds.cpp)

What the port needed:

- **A fix to Boost.Asio.** Asio assumes GCC always comes with libstdc++, but QNX pairs GCC with LLVM's
  libc++, which lacks `<experimental/string_view>`. Worked around here with one define in the toolchain
  file; fixed upstream in [chriskohlhoff/asio#1790](https://github.com/chriskohlhoff/asio/pull/1790)
  (patch: [`patches/boost-asio/`](patches/boost-asio/)).
- **A small Pinocchio change** so the unit tests can find their robot files at a path on the target
  rather than on the build machine ([`patches/pinocchio/0001-model-dir-cache-variable.patch`](patches/pinocchio/)),
  **merged upstream** in [stack-of-tasks/pinocchio#3002](https://github.com/stack-of-tasks/pinocchio/pull/3002) (closes [#2995](https://github.com/stack-of-tasks/pinocchio/issues/2995)).
- **A CMake toolchain file** for QNX ([`cmake/qnx-x86_64.cmake`](cmake/qnx-x86_64.cmake)) and two build scripts.

## 2. The demo: a robot arm that needs a real-time OS

A real robot arm expects a fresh torque command every millisecond. If its controller goes quiet, it puts
its brakes on. `pin-arm` reproduces that on QNX:

| Thread | Priority | What it does |
|---|---|---|
| plant (the "robot") | 60, SCHED_FIFO | Every 1 ms: applies the latest torques to the Panda's real dynamics (Pinocchio **ABA**), publishes its new state. Brakes if no new command has arrived for 5 ms. |
| controller | **50** (real-time) or **10** (ordinary) | Woken by each new state: inverse kinematics along a figure-eight (Pinocchio **Jacobians**), then computed-torque control (Pinocchio **RNEA**). Same code in both modes; only the priority differs. |
| reporter | 20 | 30 times a second: streams the arm's state to the browser. |
| `pin-hog` | 10 | "Other software": 4 busy threads at the priority a normal program gets. Switched on and off from the browser. |

The browser view (three.js) is served by `pin-arm` itself and shows the arm in 3D, where the controller
wants it (orange ghost), the gripper's path, and what the robot sees.

### Results (60 s per phase)

From [`results/2026-11-13-arm-experiment.log`](results/2026-11-13-arm-experiment.log):

| Controller | Other software | Robot steps with no new command | Times the robot would have braked | Gripper error (rms) |
|---|---|---|---|---|
| real-time (50) | none | 0.06% | **0** | 0.28 mm |
| real-time (50) | 4 busy threads | 0.06% | **0** | 0.28 mm |
| ordinary (10) | none | 0.08% | **0** | 0.54 mm |
| ordinary (10) | 4 busy threads | **85.9%** | **7,612** | 5.79 mm |

With other software running, the ordinary controller has to take turns with it and goes quiet for 7 to
117 ms at a time. The real-time controller pre-empts it and doesn't notice it's there.

### Being honest about the virtual machine

The robot is simulated inside the same VM as its controller, and the VM itself sometimes stops: Windows/WSL
deschedules it for a few milliseconds, occasionally hundreds. No QNX thread can run then, whatever its priority.

- **Robot time.** When the VM pauses, the simulated robot's clock pauses with it; it doesn't "catch up"
  missed steps. Every pause is counted and reported (`vm pauses` in the log).
- **Same CPU.** The robot, controller and reporter threads share one CPU, so a pause freezes them together.
- **`-k`, VM only.** A priority-1 busy thread on each CPU keeps the VM's virtual CPUs from going idle,
  because the host is slow to wake an idle virtual CPU. Priority 1 is below everything else in the test,
  including the "other software". On real hardware this isn't needed.
- **Host noise still shows.** In the same run, during the last phase (real-time, again) the host was busy
  (629 VM pauses in the minute instead of 31 to 46) and the real-time controller missed the 5 ms limit 17
  times. The log shows it.
- **Retakes.** The public page ([qnx-pinocchio.vercel.app](https://qnx-pinocchio.vercel.app)) plays a recording of a live run ([`tools/record-demo.py`](tools/record-demo.py)).
  The first take was spoiled when a VM pause braked the arm during the real-time part; the page uses the
  second take. Frames are as streamed by QNX; only the two counters are rebased to start at zero.

## Try it

Needs QNX SDP 8.0 (free non-commercial licence) on Linux or WSL2, and about 8 GB of RAM.

```sh
source ~/qnx800/qnxsdp-env.sh
tools/build-deps.sh                    # Eigen, Boost, urdfdom... into stage/x86_64
tools/build-pinocchio.sh               # Pinocchio (TESTS=1 adds its unit tests: a few hours)
cmake -S . -B build/apps -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/qnx-x86_64.cmake \
      -DCMAKE_PREFIX_PATH=$PWD/stage/x86_64 && cmake --build build/apps
tools/qnx/stage-target.sh              # everything the VM needs, in build/target

# The live demo: then open http://localhost:8090/
tools/qnx/vm-image.sh --demo && tools/qnx/vm-run.sh

# The experiment, or the tests (output printed when done)
AUTOTEST_ENV="STEPS=arm ARM_SECS=60 ARM_ARGS=-k" tools/qnx/vm-image.sh --autotest && tools/qnx/vm-test.sh
AUTOTEST_ENV="STEPS=probes,smoke,tests" tools/qnx/vm-image.sh --autotest && VM_TIMEOUT=3600 tools/qnx/vm-test.sh
```

## What's where

| Path | |
|---|---|
| `src/arm/arm.hpp`, `arm.cpp` | The maths: the path, the controller (IK + computed torque) and the simulated robot. No threads. |
| `src/arm/rt.hpp`, `rt.cpp` | The OS calls a real-time loop needs: clock, priorities, CPU pinning, memory locking. |
| `src/arm/pin_arm.cpp` | The demo program: threads, safety reflex, experiment, browser API. |
| `src/arm/arm_sim.cpp` | The same maths in simulated time, to check it on any machine. |
| `src/telemetry/sse.c` | A tiny web server: files, a live event stream and a JSON API. |
| `viewer/` | The 3D browser view (three.js + urdf-loader). |
| `src/pin_smoke.cpp`, `tools/parity.py` | First test on QNX and the comparison with Linux. |
| `src/probes/` | The strtod and eigenvalue investigations. |
| `cmake/`, `patches/`, `tools/` | Toolchain, patches and build/VM scripts. |

## Licences

This project: MIT (see [LICENSE](LICENSE)). Pinocchio: BSD-2-Clause. Panda model and meshes (example-robot-data,
from Franka Emika's franka_ros): Apache-2.0. three.js and urdf-loader: MIT, loaded from a CDN.
Dependencies built by `tools/build-deps.sh` (downloaded, not stored here): Eigen (MPL-2.0), Boost (BSL-1.0),
urdfdom, urdfdom_headers and console_bridge (BSD-3-Clause), tinyxml2 (zlib).
QNX SDP is not included; build with your own licence.
