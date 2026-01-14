#ifndef QUATERNION_UTILS_HPP
#define QUATERNION_UTILS_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

class QuaternionUtils
{
public:
    /**
     * @brief 计算两个四元数之间的误差四元数 (ACFly 风格)
     * 公式: q_err = q_meas * q_est_inv
     */
    static Eigen::Quaterniond compute_error(const Eigen::Quaterniond &q_meas, const Eigen::Quaterniond &q_est)
    {
        // 计算旋转误差：从估计姿态旋转到测量姿态所需的转动
        Eigen::Quaterniond q_err = q_meas * q_est.conjugate();
        q_err.normalize();

        // 确保四元数在同一半球，防止旋转“绕远路”
        if (q_err.w() < 0)
        {
            q_err.coeffs() *= -1.0;
        }
        return q_err;
    }

    /**
     * @brief 将误差四元数转换为 3D 旋转矢量 (Rotation Vector)
     * 这是 ACFly ESO 效果好的核心数学基础
     */
    static Eigen::Vector3d quaternion_to_error_vector(const Eigen::Quaterniond &q_err)
    {
        // 提取旋转矢量: theta * unit_axis
        // 由于是控制误差，theta 通常很小，使用 sin(theta/2) ≈ theta/2 的近似
        double w = std::clamp(q_err.w(), -1.0, 1.0);
        double theta_half = std::acos(w);
        double sin_theta_half = std::sqrt(1.0 - w * w);

        if (sin_theta_half < 1e-6)
        {
            // 角度极小时，直接使用虚部向量
            return 2.0 * q_err.vec();
        }
        else
        {
            // 标准变换: 2 * (theta_half / sin_theta_half) * vec
            return 2.0 * theta_half / sin_theta_half * q_err.vec();
        }
    }

    /**
     * @brief 欧拉角转四元数 (航向角偏置处理)
     */
    static Eigen::Quaterniond euler_to_quaternion(double roll, double pitch, double yaw)
    {
        return Eigen::Quaterniond(
            Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
    }

    /**
     * @brief 四元数转欧拉角 (用于绘图调试)
     */
    static Eigen::Vector3d quaternion_to_euler(const Eigen::Quaterniond &q)
    {
        return q.toRotationMatrix().eulerAngles(2, 1, 0).reverse();
    }
};

#endif