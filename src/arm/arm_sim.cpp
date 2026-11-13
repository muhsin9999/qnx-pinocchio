// arm_sim.cpp - runs the Controller and the Plant in simulated time (no threads,
// no clocks), to check the maths on any machine:
//   pin-arm-sim <panda.urdf> [stall_ms] [stall_every_ms]
// The plant steps every 0.5 ms; the controller runs every 1 ms. With stall_ms,
// the controller is skipped for stall_ms every stall_every_ms (the plant keeps
// applying the last torque), which is what a late controller looks like to the robot.
#include "arm.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace pin = pinocchio;

int main(int argc, char **argv)
{
    if (argc < 2) { std::fprintf(stderr, "usage: %s panda.urdf [stall_ms] [stall_every_ms]\n", argv[0]); return 2; }
    const int stall_ms = argc > 2 ? std::atoi(argv[2]) : 0;
    const int every_ms = argc > 3 ? std::atoi(argv[3]) : 500;
    pin::Model model;
    pin::urdf::buildModel(argv[1], model);
    pin::Data data(model);
    const auto tool = model.getFrameId("panda_hand_tcp");

    arm::Plant plant(model);
    arm::Controller ctl(model, "panda_hand_tcp");
    ctl.reset(plant.q());
    arm::Vec tau = arm::Vec::Zero(model.nv);
    double worst_mm = 0, sum2 = 0, worst_tau = 0;
    long n = 0;
    const double plant_dt = 0.0005;
    for (long k = 0; k < 2 * 12000; k++) {  // 12 s
        const double t = k * plant_dt;
        const long ms = k / 2;
        const bool stalled = stall_ms && (ms % every_ms) >= every_ms - stall_ms;
        if (k % 2 == 0 && !stalled) {
            ctl.update(plant.q(), plant.v(), t, 0.001, tau);
            worst_tau = std::max(worst_tau, tau.head(7).cwiseAbs().cwiseQuotient(model.effortLimit.head(7)).maxCoeff());
        }
        plant.step(plant_dt, tau);
        if (t > 3.0 && k % 2 == 0) {  // after the glide-in
            pin::framesForwardKinematics(model, data, plant.q());
            const double e = (data.oMf[tool].translation() - ctl.tool_target()).norm() * 1000;
            worst_mm = std::max(worst_mm, e);
            sum2 += e * e;
            n++;
        }
        if (k % 4000 == 0)
            std::printf("t=%5.1f  gripper %6.3f %6.3f %6.3f  target %6.3f %6.3f %6.3f\n", t,
                        data.oMf[tool].translation()[0], data.oMf[tool].translation()[1], data.oMf[tool].translation()[2],
                        ctl.tool_target()[0], ctl.tool_target()[1], ctl.tool_target()[2]);
    }
    std::printf("stall %d ms every %d ms: gripper error rms %.2f mm, worst %.2f mm, peak torque %.0f%% of limit\n",
                stall_ms, every_ms, std::sqrt(sum2 / n), worst_mm, worst_tau * 100);
    return 0;
}
