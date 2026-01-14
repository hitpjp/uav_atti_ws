#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "std_msgs/msg/float64.hpp"
#include "mimo_adrc_system/AttitudeESO.hpp"
#include "mimo_adrc_system/AttitudeController.hpp"
#include "mimo_adrc_system/TargetTracker.hpp"
#include "mimo_adrc_system/QuaternionUtils.hpp"

class HighPrecisionAdrcNode : public rclcpp::Node
{
public:
    HighPrecisionAdrcNode() : Node("high_precision_adrc_node")
    {
        Eigen::Matrix3d J;
        J << 0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.15;
        eso_ = std::make_unique<AttitudeESO>(0.001, J);
        controller_ = std::make_unique<AttitudeController>(J);
        tracker_p_ = std::make_unique<TargetTracker>(0.001);

        last_tau_.setZero();
        filtered_dist_.setZero();

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&HighPrecisionAdrcNode::odom_callback, this, std::placeholders::_1));
        wrench_pub_ = this->create_publisher<geometry_msgs::msg::Wrench>("/cmd_wrench_body", 10);
        eso_plot_pub_ = this->create_publisher<std_msgs::msg::Float64>("/plot/eso_dist", 10);
    }

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        double t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        Eigen::Quaterniond q_meas(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                  msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
        Eigen::Vector3d w_meas(msg->twist.twist.angular.x, msg->twist.twist.angular.y, msg->twist.twist.angular.z);

        // 1. ESO 修正步
        eso_->run(w_meas);

        // 2. 指令平滑
        double raw_target_p = (t >= 5.0) ? 10.0 * M_PI / 180.0 : 0.0;
        tracker_p_->update(raw_target_p);

        // 3. 信号处理
        Eigen::Vector3d raw_dist = eso_->get_EsDisturbance();
        filtered_dist_ = 0.88 * filtered_dist_ + 0.12 * raw_dist;
        Eigen::Vector3d compensated_dist = filtered_dist_ + 0.008 * eso_->get_disturbance_dot();

        // 4. 计算控制律 (使用修正后的 ESO 接口名)
        Eigen::Quaterniond q_target(Eigen::AngleAxisd(tracker_p_->x1, Eigen::Vector3d::UnitY()));
        Eigen::Quaterniond q_err = QuaternionUtils::compute_error(q_meas, q_target);

        last_tau_ = controller_->compute_torque(
            QuaternionUtils::quaternion_to_error_vector(q_err),
            Eigen::Vector3d(0, tracker_p_->x2, 0),
            Eigen::Vector3d(0, tracker_p_->x3, 0),
            Eigen::Vector3d(0, tracker_p_->x4, 0),
            eso_->get_EsAngularRate(), // 修正此处：改为对齐头文件的名称
            eso_->get_EsMainPower(),   // 修正此处：获取模型惯性项
            compensated_dist);

        // 5. ESO 模型步
        eso_->update_u(last_tau_);

        // 6. 发布
        geometry_msgs::msg::Wrench w_msg;
        w_msg.torque.x = last_tau_.x();
        w_msg.torque.y = last_tau_.y();
        w_msg.torque.z = last_tau_.z();
        wrench_pub_->publish(w_msg);

        auto plot_msg = std_msgs::msg::Float64();
        plot_msg.data = compensated_dist.y() * 0.1;
        eso_plot_pub_->publish(plot_msg);
    }

    Eigen::Vector3d last_tau_, filtered_dist_;
    std::unique_ptr<AttitudeESO> eso_;
    std::unique_ptr<AttitudeController> controller_;
    std::unique_ptr<TargetTracker> tracker_p_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr wrench_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr eso_plot_pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HighPrecisionAdrcNode>());
    rclcpp::shutdown();
    return 0;
}