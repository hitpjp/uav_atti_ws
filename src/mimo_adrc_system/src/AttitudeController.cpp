#include "mimo_adrc_system/AttitudeController.hpp"

AttitudeController::AttitudeController(const Eigen::Matrix3d &J) : J_mat_(J)
{
    set_params(5.0, 10.0, 25.0, 0.1);
}

void AttitudeController::set_params(double p1, double p2, double p3, double T)
{
    p1_ = p1;
    p2_ = p2;
    p3_ = p3;
    T_const_ = T;
}

Eigen::Vector3d AttitudeController::compute_torque(
    const Eigen::Vector3d &q_err_vec, const Eigen::Vector3d &target_rate,
    const Eigen::Vector3d &target_acc, const Eigen::Vector3d &target_jerk,
    const Eigen::Vector3d &est_rate, const Eigen::Vector3d &est_main_power,
    const Eigen::Vector3d &disturbance)
{
    // ACFly 强化前馈控制律
    Eigen::Vector3d rate_sp = (q_err_vec * p1_) + target_rate;
    Eigen::Vector3d Tv1 = p1_ * (target_rate - est_rate) + target_acc;
    Eigen::Vector3d est_total_accel = est_main_power + disturbance;
    Eigen::Vector3d Tv2 = p1_ * (target_acc - est_total_accel) + target_jerk;
    Eigen::Vector3d Ta1 = p2_ * (Tv1 - est_total_accel) + Tv2;
    Eigen::Vector3d accel_fb = p2_ * (rate_sp - est_rate) + Tv1;
    Eigen::Vector3d accel_err = accel_fb - est_total_accel;

    // 合成最终角加速度并转为力矩
    return J_mat_ * (est_main_power + T_const_ * (p3_ * accel_err + Ta1));
}