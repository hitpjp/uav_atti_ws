#ifndef ATTITUDE_ESO_HPP
#define ATTITUDE_ESO_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>

class AttitudeESO
{
public:
    // 构造函数传入 dt 和 惯量矩阵 J
    AttitudeESO(double dt, const Eigen::Matrix3d &J);

    void set_gains(double b01, double b02, double b03);

    // 更新观测器：传入测量四元数和控制器输出的力矩
    void update(const Eigen::Quaterniond &q_meas, const Eigen::Vector3d &tau_ctrl);

    // 获取原始扰动观测值 (z3)
    Eigen::Vector3d get_disturbance() const { return z3_tau; }

    // 获取 ACFly 风格的相位超前补偿后的扰动值 (z3 + T_lead * dz3)
    Eigen::Vector3d get_compensated_disturbance(double T_lead) const;

private:
    double fal(double e, double alpha, double delta);

    double dt_;
    Eigen::Matrix3d J_mat_;
    Eigen::Matrix3d J_inv_;

    // 状态量
    Eigen::Quaterniond z1_q; // 姿态估计
    Eigen::Vector3d z2_w;    // 角速度估计
    Eigen::Vector3d z3_tau;  // 扰动加速度估计 (rad/s^2)

    // 增益
    double beta01_, beta02_, beta03_;
};

#endif