#ifndef DISTURBANCE_MODEL_HPP
#define DISTURBANCE_MODEL_HPP

#include <Eigen/Dense>
#include <random>

class DisturbanceModel
{
public:
    DisturbanceModel();

    /**
     * @brief 计算当前时刻的综合扰动
     * @param time 系统当前运行时间
     * @return Eigen::Vector6d [force_dist, torque_dist]
     */
    Eigen::Matrix<double, 6, 1> get_disturbance(double time);

private:
    // 随机数生成器，用于模拟传感器噪声或高频振动
    std::default_random_engine generator_;
    std::normal_distribution<double> noise_dist_;
};

#endif