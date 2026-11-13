// arm.hpp - the maths of the demo, with no threads and no timing in it.
//
// Three pieces, each a small class:
//   Path        where the gripper should be at time t (a figure-eight in the air)
//   Controller  turns "where the gripper should be" into joint torques, once per
//               millisecond: inverse kinematics, then computed-torque control
//   Plant       the simulated robot: applies torques to the Panda arm's real
//               masses and inertias and moves it forward in time (forward dynamics)
//
// pin_arm.cpp runs the Controller and the Plant in separate real-time threads.
// Pinocchio does the heavy maths in both:
//   - Controller: forwardKinematics, computeFrameJacobian (inverse kinematics) and
//     rnea (the torques needed for a wanted acceleration)
//   - Plant:      aba (the acceleration that given torques produce)
#pragma once

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include <string>

namespace arm {

using Vec = Eigen::VectorXd;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

// ---------------------------------------------------------------------------
// Path: a figure-eight in front of the robot, gripper pointing down.
// One loop takes `period_s` seconds. During the first `blend_s` seconds the
// target glides from where the gripper starts to the figure-eight, so the
// arm never has to jump.
struct Path {
    Vec3 centre{0.45, 0.0, 0.42};  // metres, in the robot's base frame
    double half_width = 0.16;      // sideways (y) size of the figure-eight
    double half_height = 0.09;     // up-down (z) size
    double period_s = 4.0;
    double blend_s = 2.0;
    Vec3 start{0.0, 0.0, 0.0};     // where the gripper was when the path began
    Mat3 orientation = (Mat3() << 1, 0, 0,  0, -1, 0,  0, 0, -1).finished();  // pointing down

    // Target position and velocity at time t (seconds since the path began).
    void at(double t, Vec3 &pos, Vec3 &vel) const;
};

// ---------------------------------------------------------------------------
// Controller: called once per control cycle (1 kHz).
//
//   1. Inverse kinematics (closed-loop, damped least squares): move a set of
//      "desired joint angles" q_des so the gripper follows the path. Uses the
//      gripper's Jacobian (how each joint's speed moves the gripper).
//   2. Computed-torque control: torque = RNEA(q, v, a_wanted), where
//      a_wanted = a_des + Kp * (q_des - q) + Kd * (v_des - v).
//      RNEA uses the arm's real masses, so gravity and the arm's own swinging
//      are cancelled exactly and the PD gains only fix small errors.
//
// The first update() after reset() starts the inverse kinematics from the arm's
// current position.
class Controller {
public:
    Controller(const pinocchio::Model &model, const std::string &tool_frame);
    void reset(const Vec &q_now);  // start following the path from here
    // q, v: the arm's measured state. t: path time. dt: time since the previous
    // call. Writes the torque command into tau.
    void update(const Vec &q, const Vec &v, double t, double dt, Vec &tau);

    const Vec &q_des() const { return q_des_; }
    Vec3 tool_target() const { return target_; }
    Path path;

    double kp = 400.0, kd = 40.0;      // joint PD gains (1/s^2, 1/s): 20 rad/s, critically damped
    double k_ik = 20.0;                // how fast inverse kinematics pulls the gripper onto the path (1/s)
    double damping = 0.02;             // damped least squares, keeps IK calm near awkward poses
    double k_posture = 2.0;            // pulls spare joint motion towards a comfortable posture

private:
    const pinocchio::Model &model_;
    pinocchio::Data ik_data_, dyn_data_;
    pinocchio::FrameIndex tool_;
    bool started_ = false;
    double t0_ = 0;
    Vec q_des_, v_des_, v_des_prev_, a_des_, a_cmd_, posture_, v_max_, tau_max_;
    Eigen::Matrix<double, 6, Eigen::Dynamic> J_;
    Eigen::Matrix<double, 6, 6> JJt_;
    Eigen::LDLT<Eigen::Matrix<double, 6, 6>> JJt_ldlt_;
    Eigen::Matrix<double, 6, 1> task_, y_;
    Vec3 target_;
};

// ---------------------------------------------------------------------------
// Plant: the simulated Panda. step() advances it by dt with the torque it was
// last given (like a real motor driver, it keeps applying the last command
// until a new one arrives).
//
// Safety reflex, like a real robot's: if no new command has arrived for
// longer than the limit, the robot stops (brakes on) and stays stopped until
// someone resets it.
class Plant {
public:
    explicit Plant(const pinocchio::Model &model);
    void set_state(const Vec &q, const Vec &v);
    void step(double dt, const Vec &tau);
    void brake() { stopped_ = true; v_.setZero(); }
    void release() { stopped_ = false; }
    bool stopped() const { return stopped_; }
    const Vec &q() const { return q_; }
    const Vec &v() const { return v_; }

private:
    const pinocchio::Model &model_;
    pinocchio::Data data_;
    Vec q_, v_;
    bool stopped_ = false;
};

// The Panda's "ready" posture (arm raised, gripper pointing down, fingers open).
Vec ready_posture(const pinocchio::Model &model);

}  // namespace arm
