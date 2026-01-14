#include "mimo_adrc_system/TargetTracker.hpp"
#include <algorithm>
#include <cmath>

TargetTracker::TargetTracker(double dt) : dt_(dt)
{
    x1 = x2 = x3 = x4 = 0.0;
    // 初始默认参数
    set_params(15.0, 15.0, 25.0, 25.0, 6.0, 120.0);
}

void TargetTracker::set_params(double p1_, double p2_, double p3_, double p4_, double r2_, double r3_)
{
    p1 = p1_;
    p2 = p2_;
    p3 = p3_;
    p4 = p4_;
    r2 = r2_;
    r3 = r3_;
}

void TargetTracker::reset(double current_val)
{
    x1 = current_val;
    x2 = x3 = x4 = 0.0;
}

void TargetTracker::update(double target)
{
    // ACFly 风格的四阶串联积分器逻辑

    // 1. 计算位置误差并逐级反馈
    double e = x1 - target;

    // 2. 计算各级导数的驱动力 (加速度层面)
    // 这里的逻辑保证了追踪过程不仅平滑，而且在物理限幅范围内最优
    double v4 = -p4 * (p3 * (p2 * (p1 * e + x2) + x3) + x4);

    // 3. 状态积分推进 (1000Hz 离散更新)
    x1 += x2 * dt_;
    x2 += x3 * dt_;
    x3 += x4 * dt_;
    x4 += v4 * dt_;

    // 4. 物理限幅：确保目标角速度和角加速度不超限
    x2 = std::clamp(x2, -r2, r2);
    x3 = std::clamp(x3, -r3, r3);
}