#ifndef TARGET_TRACKER_HPP
#define TARGET_TRACKER_HPP

#include <Eigen/Dense>

class TargetTracker
{
public:
    /**
     * @param dt 采样周期 (1000Hz -> 0.001)
     */
    TargetTracker(double dt);

    // 设置滤波器增益 P1-P4 和 物理限制 (最大速度 r2, 最大加速度 r3)
    void set_params(double p1, double p2, double p3, double p4, double r2, double r3);

    /**
     * @brief 步进更新 (ACFly TD4 核心算法)
     * @param target 输入的原始指令 (阶跃信号)
     */
    void update(double target);

    // 获取跟踪状态
    double get_x1() { return x1; } // 平滑后的目标角度
    double get_x2() { return x2; } // 目标角速度 (用于速度环前馈)
    double get_x3() { return x3; } // 目标角加速度 (用于加速度环前馈 - Tv1)
    double get_x4() { return x4; } // 目标角加加速度 (Tv2)

    void reset(double current_val);
    double x1, x2, x3, x4;

private:
    double dt_;
    double p1, p2, p3, p4; // 反馈增益
    double r2, r3;         // 物理限幅

    // TD4 四个状态量
    // double x1, x2, x3, x4;
};

#endif