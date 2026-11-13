// arm.cpp - see arm.hpp.
#include "arm.hpp"

#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pin = pinocchio;

namespace arm {

static double smoothstep(double x)  // 0 -> 1 with zero slope at both ends
{
    x = std::clamp(x, 0.0, 1.0);
    return x * x * (3 - 2 * x);
}

void Path::at(double t, Vec3 &pos, Vec3 &vel) const
{
    const double w = 2 * M_PI / period_s;
    // The figure-eight: sideways once per loop, up-down twice per loop.
    Vec3 p = centre + Vec3(0, half_width * std::sin(w * t), half_height * std::sin(2 * w * t));
    Vec3 dp(0, half_width * w * std::cos(w * t), 2 * half_height * w * std::cos(2 * w * t));
    // Glide in from the start position.
    const double s = smoothstep(t / blend_s);
    const double x = std::clamp(t / blend_s, 0.0, 1.0);
    const double ds = (x > 0 && x < 1) ? 6 * x * (1 - x) / blend_s : 0.0;
    pos = (1 - s) * start + s * p;
    vel = s * dp + ds * (p - start);
}

Vec ready_posture(const pin::Model &model)
{
    Vec q = pin::neutral(model);
    const double ready[7] = {0, -M_PI / 4, 0, -3 * M_PI / 4, 0, M_PI / 2, M_PI / 4};
    for (int i = 0; i < 7 && i < model.nq; i++) q[i] = ready[i];
    for (int i = 7; i < model.nq; i++) q[i] = 0.035;  // fingers open (3.5 cm each)
    return q;
}

// ---------------------------------------------------------------------------
Controller::Controller(const pin::Model &model, const std::string &tool_frame)
    : model_(model), ik_data_(model), dyn_data_(model)
{
    if (!model.existFrame(tool_frame)) throw std::runtime_error("no frame named " + tool_frame);
    tool_ = model.getFrameId(tool_frame);
    const int nv = model.nv;
    q_des_ = ready_posture(model);
    v_des_ = v_des_prev_ = a_des_ = a_cmd_ = Vec::Zero(nv);
    posture_ = q_des_;
    v_max_ = 0.8 * model.velocityLimit;  // stay below the robot's joint speed limits
    tau_max_ = model.effortLimit;
    J_.setZero(6, nv);
    // Gripper orientation: the one it has in the ready posture (pointing down).
    pin::framesForwardKinematics(model, ik_data_, q_des_);
    path.orientation = ik_data_.oMf[tool_].rotation();
}

void Controller::reset(const Vec &q_now)
{
    started_ = false;
    q_des_ = q_now;
    v_des_.setZero();
    v_des_prev_.setZero();
    a_des_.setZero();
}

void Controller::update(const Vec &q, const Vec &v, double t, double dt, Vec &tau)
{
    if (!started_) {  // begin the path from wherever the gripper is now
        pin::framesForwardKinematics(model_, ik_data_, q_des_);
        path.start = ik_data_.oMf[tool_].translation();
        t0_ = t;
        started_ = true;
    }
    dt = std::clamp(dt, 1e-5, 0.02);  // a late cycle must not make the IK jump

    // --- 1. Inverse kinematics: update q_des so the gripper follows the path.
    Vec3 target_vel;
    path.at(t - t0_, target_, target_vel);
    pin::forwardKinematics(model_, ik_data_, q_des_);
    pin::updateFramePlacement(model_, ik_data_, tool_);
    const pin::SE3 &tool = ik_data_.oMf[tool_];
    // Wanted gripper velocity (6 numbers: linear then angular, in the base frame):
    // the path's own velocity plus a pull back onto the path.
    task_.head<3>() = target_vel + k_ik * (target_ - tool.translation());
    task_.tail<3>() = k_ik * pin::log3(path.orientation * tool.rotation().transpose());
    pin::computeFrameJacobian(model_, ik_data_, q_des_, tool_, pin::LOCAL_WORLD_ALIGNED, J_);
    // Damped least squares: v_des = J^T (J J^T + damping^2 I)^-1 task
    JJt_.noalias() = J_ * J_.transpose();
    JJt_.diagonal().array() += damping * damping;
    JJt_ldlt_.compute(JJt_);
    y_ = JJt_ldlt_.solve(task_);
    v_des_.noalias() = J_.transpose() * y_;
    // The arm has 7 joints for a 6-number task: use the spare freedom to drift
    // towards a comfortable posture, without disturbing the gripper
    // (projected through I - J^T (J J^T)^-1 J).
    a_cmd_ = k_posture * (posture_ - q_des_);           // a_cmd_ used as scratch here
    y_ = JJt_ldlt_.solve(J_ * a_cmd_);
    a_cmd_.noalias() -= J_.transpose() * y_;
    v_des_ += a_cmd_;
    v_des_ = v_des_.cwiseMax(-v_max_).cwiseMin(v_max_);
    q_des_ = pin::integrate(model_, q_des_, v_des_ * dt);
    q_des_ = q_des_.cwiseMax(model_.lowerPositionLimit).cwiseMin(model_.upperPositionLimit);
    // Wanted acceleration, smoothed (a raw difference of velocities is noisy).
    a_des_ += (dt / (dt + 0.01)) * ((v_des_ - v_des_prev_) / dt - a_des_);
    v_des_prev_ = v_des_;

    // --- 2. Computed-torque control.
    a_cmd_ = a_des_ + kp * pin::difference(model_, q, q_des_) + kd * (v_des_ - v);
    tau = pin::rnea(model_, dyn_data_, q, v, a_cmd_);
    tau = tau.cwiseMax(-tau_max_).cwiseMin(tau_max_);  // the motors' torque limits
}

// ---------------------------------------------------------------------------
Plant::Plant(const pin::Model &model) : model_(model), data_(model)
{
    q_ = ready_posture(model);
    v_ = Vec::Zero(model.nv);
}

void Plant::set_state(const Vec &q, const Vec &v)
{
    q_ = q;
    v_ = v;
}

void Plant::step(double dt, const Vec &tau)
{
    if (stopped_) {  // brakes on: the arm holds still
        v_.setZero();
        return;
    }
    // Forward dynamics: the joint accelerations these torques produce, given the
    // arm's masses, its current motion and gravity. Then semi-implicit Euler.
    const Vec &ddq = pin::aba(model_, data_, q_, v_, tau);
    v_ += ddq * dt;
    q_ = pin::integrate(model_, q_, v_ * dt);
    // Mechanical end stops.
    for (int i = 0; i < model_.nq; i++) {
        if (q_[i] < model_.lowerPositionLimit[i]) { q_[i] = model_.lowerPositionLimit[i]; v_[i] = 0; }
        if (q_[i] > model_.upperPositionLimit[i]) { q_[i] = model_.upperPositionLimit[i]; v_[i] = 0; }
    }
}

}  // namespace arm
