#include "mimo_adrc_system/AttitudeController.hpp"

AttitudeController::AttitudeController(const Eigen::Matrix3d &J) : J_mat_(J)
{
    // 初始默认增益 (参考 ACFly 稳健参数)
    p1_ = 10.0; // 角度环
    p2_ = 15.0; // 角速度环
    p3_ = 1.0;  // 加速度修正因子
}

void AttitudeController::set_gains(double p1, double p2, double p3)
{
    p1_ = p1;
    p2_ = p2;
    p3_ = p3;
}

Eigen::Vector3d AttitudeController::compute_torque(
    const Eigen::Vector3d &q_err_vec,
    const Eigen::Vector3d &target_rate,
    const Eigen::Vector3d &target_acc,
    const Eigen::Vector3d &est_rate,
    const Eigen::Vector3d &disturbance)
{
    // --- ACFly 核心控制逻辑复现 ---

    // 1. 角度环反馈：将角度误差转化为期望的修正角速度
    Eigen::Vector3d rate_sp = p1_ * q_err_vec + target_rate;

    // 2. 计算 Tv1 (前馈加速度项)
    // 这是 ACFly 的精妙之处：它预判了达到目标角速度所需的加速度趋势
    // 公式：Tv1 = P1 * (目标速度 - 当前估计速度) + 目标加速度
    Eigen::Vector3d Tv1 = p1_ * (target_rate - est_rate) + target_acc;

    // 3. 角速度环反馈：计算目标角加速度
    // 公式：alpha_target = P2 * (期望速度 - 当前估计速度) + Tv1
    Eigen::Vector3d target_alpha = p2_ * (rate_sp - est_rate) + Tv1;

    // 4. 扰动补偿与控制量合成
    // 最终角加速度 = 目标加速度 - 估计扰动
    Eigen::Vector3d alpha_final = target_alpha - disturbance;

    // 5. 将角加速度转化为力矩 (tau = J * alpha)
    // 显式考虑 19 维模型中的惯量耦合
    Eigen::Vector3d torque = J_mat_ * alpha_final;

    return torque;
}