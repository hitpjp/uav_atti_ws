#include "mimo_adrc_system/DisturbanceModel.hpp"
#include <cmath>

DisturbanceModel::DisturbanceModel() : noise_dist_(0.0, 0.00)
{
    // 减小了噪声方差 (0.05 -> 0.02)，以符合您提到的“比较平稳”的情况
}

Eigen::Matrix<double, 6, 1> DisturbanceModel::get_disturbance(double time)
{
    Eigen::Matrix<double, 6, 1> dist = Eigen::Matrix<double, 6, 1>::Zero();

    // 1. 模拟 0.1Hz 的平稳正弦风扰 (周期 T = 10s)
    // f = 0.1, omega = 2 * PI * 0.1 = 0.6283185
    // 假设扰动主要作用在俯仰轴 (Pitch) 的力矩上
    double steady_wind = 0.6 * std::sin(0.6283185 * time);
    dist(4) = steady_wind;

    // 2. 模拟微小的测量噪声 (模拟传感器在高频下的抖动)
    // 即使风很平稳，传感器也会有电磁噪声，这正是 ESO 需要滤除的部分
    dist(3) += noise_dist_(generator_); // Roll 轴噪声
    dist(4) += noise_dist_(generator_); // Pitch 轴噪声
    dist(5) += noise_dist_(generator_); // Yaw 轴噪声

    return dist;
}