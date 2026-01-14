#ifndef ATTITUDE_ESO_HPP
#define ATTITUDE_ESO_HPP

#include <Eigen/Dense>

class AttitudeESO
{
public:
    AttitudeESO(double dt, const Eigen::Matrix3d &J);

    void init(double T, double beta1, double beta2);

    // ACFly 双步接口
    void update_u(const Eigen::Vector3d &tau_ctrl);
    void run(const Eigen::Vector3d &w_meas);

    // 统一命名：完全对齐 ACFly 风格
    Eigen::Vector3d get_EsAngularRate() const { return z1; }      // 对应之前的 get_estimated_rate
    Eigen::Vector3d get_EsDisturbance() const { return z2; }      // 对应 get_disturbance
    Eigen::Vector3d get_EsMainPower() const { return z_inertia; } // 模型动力项
    Eigen::Vector3d get_disturbance_dot() const { return z2_dot; }

private:
    double h;
    double invT;
    Eigen::Matrix3d b_mat;

    Eigen::Vector3d z1; // 估计角速度
    Eigen::Vector3d z2; // 估计总扰动
    Eigen::Vector3d z2_dot;
    Eigen::Vector3d z_inertia;

    double beta1_gain;
    double beta2_gain;
};

#endif