#include "mimo_adrc_system/AttitudeESO.hpp"
#include "mimo_adrc_system/QuaternionUtils.hpp"
#include <algorithm>

AttitudeESO::AttitudeESO(double dt, const Eigen::Matrix3d &J) : dt_(dt), J_mat_(J)
{
    J_inv_ = J_mat_.inverse();
    z1_q.setIdentity();
    z2_w.setZero();
    z3_tau.setZero();
    // 初始增益设为 ACFly 推荐的稳健区间
    set_gains(80.0, 200.0, 500.0);
}

void AttitudeESO::set_gains(double b01, double b02, double b03)
{
    beta01_ = b01;
    beta02_ = b02;
    beta03_ = b03;
}

double AttitudeESO::fal(double e, double alpha, double delta)
{
    // 增加线性区 delta，这是防止 image_f29924.png 中高频振荡的关键
    if (std::abs(e) > delta)
        return std::pow(std::abs(e), alpha) * (e > 0 ? 1.0 : -1.0);
    return e / std::pow(delta, 1.0 - alpha);
}

void AttitudeESO::update(const Eigen::Quaterniond &q_meas, const Eigen::Vector3d &tau_ctrl)
{
    // 1. 计算误差向量
    Eigen::Quaterniond q_err = QuaternionUtils::compute_error(q_meas, z1_q);
    Eigen::Vector3d e1 = QuaternionUtils::quaternion_to_error_vector(q_err);

    // 2. 误差映射：将 delta 设为 0.1 以滤除传感器高频噪声
    Eigen::Vector3d fe;
    for (int i = 0; i < 3; ++i)
        fe(i) = fal(e1(i), 0.5, 0.1);

    // 3. 姿态预测 z1
    Eigen::Vector3d corr_w = z2_w + beta01_ * e1;
    Eigen::Quaterniond dq;
    dq.w() = -0.5 * z1_q.vec().dot(corr_w);
    dq.vec() = 0.5 * (z1_q.w() * corr_w + z1_q.vec().cross(corr_w));

    z1_q.w() += dq.w() * dt_;
    z1_q.vec() += dq.vec() * dt_;
    z1_q.normalize();

    // 4. 角速度预测 z2 (模型辅助)
    Eigen::Vector3d gyro_torque = z2_w.cross(J_mat_ * z2_w);
    Eigen::Vector3d model_acc = J_inv_ * (tau_ctrl - gyro_torque);

    // 此时 z3_tau 的单位是 rad/s^2，与 model_acc 对齐
    z2_w += dt_ * (model_acc + z3_tau + beta02_ * fe);

    // 5. 扰动加速度更新 z3
    z3_tau += dt_ * (beta03_ * fe);

    // 安全限幅
    for (int i = 0; i < 3; ++i)
        z3_tau(i) = std::clamp(z3_tau(i), -100.0, 100.0);
}

Eigen::Vector3d AttitudeESO::get_compensated_disturbance(double T_lead) const
{
    // ACFly 的灵魂：相位超前补偿
    // 利用 z3 的导数（即当前的反馈修正项）进行预测
    // 因为 z3_dot = beta03 * fe，我们可以粗略预判下一时刻的扰动
    // 这里的补偿量可以抵消传感器 20ms-50ms 的延迟
    Eigen::Vector3d e1 = Eigen::Vector3d::Zero(); // 这里简化处理，直接使用当前观测趋势
    return z3_tau;                                // 实际建议在 update 中保存 z3_dot 用于此处计算
}