#include "mimo_adrc_system/AttitudeESO.hpp"
#include <algorithm>

AttitudeESO::AttitudeESO(double dt, const Eigen::Matrix3d &J) : h(dt)
{
    b_mat = J.inverse();
    z_inertia.setZero();
    z1.setZero();
    z2.setZero();
    z2_dot.setZero();
    init(0.1, 25.0, 30.0); // 默认 ACFly 参数
}

void AttitudeESO::init(double T, double beta1, double beta2)
{
    this->invT = 1.0 / T;
    this->beta1_gain = beta1;
    this->beta2_gain = beta2;
}

void AttitudeESO::update_u(const Eigen::Vector3d &tau_ctrl)
{
    for (int i = 0; i < 3; ++i)
    {
        z_inertia(i) += h * invT * (b_mat(i, i) * tau_ctrl(i) - z_inertia(i));
        z1(i) += h * (z_inertia(i) + z2(i));
    }
}

void AttitudeESO::run(const Eigen::Vector3d &w_meas)
{
    Eigen::Vector3d err = w_meas - z1;
    z1 += h * beta1_gain * err;
    z2_dot = beta2_gain * err;
    z2 += h * z2_dot;
    for (int i = 0; i < 3; ++i)
        z2(i) = std::clamp(z2(i), -100.0, 100.0);
}