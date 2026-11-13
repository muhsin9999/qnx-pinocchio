// pin-smoke: the first Pinocchio program on QNX.
// Loads a robot from URDF, computes inverse dynamics (RNEA: the joint torques
// needed for a given position, velocity and acceleration), forward dynamics
// (ABA) and the end-effector pose for fixed inputs, prints them to 17
// significant digits so tools/parity.py can compare with Linux, then times
// 10,000 RNEA calls.
//   pin-smoke <robot.urdf> [frame]
#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

namespace pin = pinocchio;

static void print(const char *name, const Eigen::VectorXd &v)
{
    std::printf("%s", name);
    for (Eigen::Index i = 0; i < v.size(); i++) std::printf(" %.17g", v[i]);
    std::printf("\n");
}

int main(int argc, char **argv)
{
    if (argc < 2) { std::fprintf(stderr, "usage: %s robot.urdf [frame]\n", argv[0]); return 2; }
    pin::Model model;
    pin::urdf::buildModel(argv[1], model);
    pin::Data data(model);
    std::printf("MODEL %s nq %d nv %d joints %d frames %d\n", model.name.c_str(), model.nq, model.nv,
                (int)model.njoints, (int)model.nframes);

    // Fixed, reproducible inputs (the same formula is used on Linux by tools/parity.py).
    Eigen::VectorXd q(model.nq), v(model.nv), a(model.nv);
    for (int i = 0; i < model.nq; i++) q[i] = 0.5 * std::sin(1.0 + i);
    for (int i = 0; i < model.nv; i++) v[i] = 0.3 * std::cos(2.0 + i);
    for (int i = 0; i < model.nv; i++) a[i] = 0.2 * std::sin(3.0 + 2.0 * i);
    q = q.cwiseMax(model.lowerPositionLimit).cwiseMin(model.upperPositionLimit);

    print("Q", q);
    print("TAU", pin::rnea(model, data, q, v, a));
    Eigen::VectorXd tau = Eigen::VectorXd::Constant(model.nv, 1.0);
    print("DDQ", pin::aba(model, data, q, v, tau));

    std::string frame = argc > 2 ? argv[2] : model.frames.back().name;
    pin::framesForwardKinematics(model, data, q);
    const auto &M = data.oMf[model.getFrameId(frame)];
    print("EE_POS", M.translation());

    const int N = 10000;
    double sink = 0;
    auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < N; k++) { q[0] += 1e-9; sink += pin::rnea(model, data, q, v, a)[0]; }
    auto t1 = std::chrono::steady_clock::now();
    double us = std::chrono::duration<double, std::micro>(t1 - t0).count() / N;
    std::printf("TIMING rnea %d calls, %.3f us per call (sink %.3g)\n", N, us, sink);
    std::printf("PIN-SMOKE OK frame %s\n", frame.c_str());
    return 0;
}
