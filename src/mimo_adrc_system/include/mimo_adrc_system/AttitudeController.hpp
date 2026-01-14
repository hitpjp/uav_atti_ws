#ifndef ATTITUDE_CONTROLLER_HPP
#define ATTITUDE_CONTROLLER_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>

class AttitudeController
{
public:
    /**
     * @param J 惯量矩阵 (用于将角加速度转换为力矩)
     */
    AttitudeController(const Eigen::Matrix3d &J);

    /**
     * @brief 设置 ACFly 风格的四级增益
     * @param p1 角度环增益 (Ps)
     * @param p2 角速度环增益 (P2)
     * @param p3 加速度补偿增益 (P3)
     */
    void set_gains(double p1, double p2, double p3);

    /**
     * @brief 核心控制律计算 (ACFly 风格)
     * @param q_err 旋转矢量误差 (来自 QuaternionUtils)
     * @param target_rate 目标角速度 (TD4.x2)
     * @param target_acc 目标角加速度 (TD4.x3 - 前馈核心)
     * @param est_rate ESO 估计的当前角速度 (z2)
     * @param disturbance ESO 估计的扰动加速度 (z3)
     */
    Eigen::Vector3d compute_torque(
        const Eigen::Vector3d &q_err_vec,
        const Eigen::Vector3d &target_rate,
        const Eigen::Vector3d &target_acc,
        const Eigen::Vector3d &est_rate,
        const Eigen::Vector3d &disturbance);

private:
    Eigen::Matrix3d J_mat_;
    double p1_, p2_, p3_;
};

#endif