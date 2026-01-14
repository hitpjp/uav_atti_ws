#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <std_msgs/msg/float64.hpp> // 用于发布绘图数据
#include <Eigen/Dense>
#include <iostream>
#include "mimo_adrc_system/DisturbanceModel.hpp" // 包含扰动模型

using namespace Eigen;

class Uav19DimSimulator : public rclcpp::Node
{
public:
    Uav19DimSimulator() : Node("uav_simulator"), sim_time_(0.0)
    {
        // 1. 严格初始化 19 维矩阵维度
        Ax_.setZero(19, 19);
        Bx_.setZero(19, 9);
        state_X_.setZero(19);
        input_U_.setZero(9);

        // 初始姿态设为单位四元数
        state_X_(3) = 1.0;

        init_system_matrices();

        // 2. 通信接口
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        // 发布扰动真值话题 (用于复现 image_f0cf0a.jpg 效果)
        true_dist_pub_ = this->create_publisher<std_msgs::msg::Float64>("/plot/true_pitch_dist", 10);

        wrench_sub_ = this->create_subscription<geometry_msgs::msg::Wrench>(
            "/cmd_wrench_body", 10,
            [this](const geometry_msgs::msg::Wrench::SharedPtr msg)
            {
                this->input_U_(0) = msg->force.x;
                this->input_U_(1) = msg->force.y;
                this->input_U_(2) = msg->force.z;
                this->input_U_(3) = msg->torque.x;
                this->input_U_(4) = msg->torque.y;
                this->input_U_(5) = msg->torque.z;
            });

        // 3. 1000Hz 物理引擎定时器
        timer_ = this->create_wall_timer(std::chrono::microseconds(1000),
                                         std::bind(&Uav19DimSimulator::physics_loop, this));

        RCLCPP_INFO(this->get_logger(), "19-Dim Simulator initialized at 1000Hz with Disturbance Model.");
    }

private:
    void init_system_matrices()
    {
        // 根据 19 维状态方程填充 A 和 B 矩阵
        Matrix3d InvJ = Vector3d(0.1, 0.1, 0.15).asDiagonal().inverse();

        // v_dot (索引 7-9) 部分
        Ax_.block<3, 3>(7, 7) = -0.1 * Matrix3d::Identity(); // 阻尼
        Bx_.block<3, 3>(7, 0) = Matrix3d::Identity() / 2.0;  // 1/m

        // w_dot (索引 10-12) 部分
        Ax_.block<3, 3>(10, 10) = -0.1 * Matrix3d::Identity(); // 阻尼
        Bx_.block<3, 3>(10, 3) = InvJ;                         // 1/J

        // 扰动项注入 (Delta f [13-15] 对 v_dot, Delta tau [16-18] 对 w_dot)
        Ax_.block<3, 3>(7, 13) = Matrix3d::Identity();
        Ax_.block<3, 3>(10, 16) = Matrix3d::Identity();
    }

    VectorXd get_derivative(const VectorXd &X, const VectorXd &U)
    {
        if (X.size() != 19)
            return VectorXd::Zero(19);

        VectorXd dX = Ax_ * X + Bx_ * U;

        // 四元数导数更新: dq = 0.5 * q * w
        Quaterniond q(X(3), X(4), X(5), X(6));
        Vector3d w = X.segment<3>(10); // 角速度索引为 10, 11, 12

        Quaterniond dq;
        dq.w() = -0.5 * q.vec().dot(w);
        dq.vec() = 0.5 * (q.w() * w + q.vec().cross(w));

        dX(3) = dq.w();
        dX(4) = dq.x();
        dX(5) = dq.y();
        dX(6) = dq.z();

        // 扰动状态的导数为0 (其演化由外部 DisturbanceModel 驱动)
        dX.segment<6>(13).setZero();

        return dX;
    }

    void physics_loop()
    {
        double dt = 0.001;
        sim_time_ += dt;

        // --- 核心步骤：注入外部扰动真值 ---
        // 从独立的 DisturbanceModel 中获取当前时刻的 0.1Hz 扰动
        auto current_dist = disturbance_gen_.get_disturbance(sim_time_);

        // 将真值直接写入 19 维状态向量的扰动项中
        state_X_.segment<3>(13) = current_dist.head<3>(); // Delta f
        state_X_.segment<3>(16) = current_dist.tail<3>(); // Delta tau

        // RK4 积分
        VectorXd k1 = get_derivative(state_X_, input_U_);
        VectorXd k2 = get_derivative(state_X_ + 0.5 * dt * k1, input_U_);
        VectorXd k3 = get_derivative(state_X_ + 0.5 * dt * k2, input_U_);
        VectorXd k4 = get_derivative(state_X_ + dt * k3, input_U_);

        state_X_ += (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        state_X_.segment<4>(3).normalize();

        publish_data(current_dist(4)); // 发布 Odom 和 Pitch 轴扰动真值
    }

    void publish_data(double true_pitch_dist)
    {
        // 1. 发布里程计
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = this->now();
        odom.header.frame_id = "world";
        odom.pose.pose.position.x = state_X_(0);
        odom.pose.pose.position.y = state_X_(1);
        odom.pose.pose.position.z = state_X_(2);
        odom.pose.pose.orientation.w = state_X_(3);
        odom.pose.pose.orientation.x = state_X_(4);
        odom.pose.pose.orientation.y = state_X_(5);
        odom.pose.pose.orientation.z = state_X_(6);
        odom_pub_->publish(odom);

        // 2. 发布扰动真值 (用于 PlotJuggler 对比)
        auto dist_msg = std_msgs::msg::Float64();
        dist_msg.data = true_pitch_dist;
        true_dist_pub_->publish(dist_msg);
    }

    MatrixXd Ax_, Bx_;
    VectorXd state_X_, input_U_;
    double sim_time_;
    DisturbanceModel disturbance_gen_; // 扰动生成器实例

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr true_dist_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr wrench_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Uav19DimSimulator>());
    rclcpp::shutdown();
    return 0;
}