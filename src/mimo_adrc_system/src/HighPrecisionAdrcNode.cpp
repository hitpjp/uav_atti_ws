#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "std_msgs/msg/float64.hpp"
#include "mimo_adrc_system/AttitudeESO.hpp"

class HighPrecisionAdrcNode : public rclcpp::Node
{
public:
    HighPrecisionAdrcNode() : Node("high_precision_adrc_node")
    {
        // 1. 严格对齐 19 维模拟器的 J 参数
        Eigen::Matrix3d J;
        J << 0.1, 0, 0,
            0, 0.1, 0,
            0, 0, 0.15;

        eso_ = std::make_unique<AttitudeESO>(0.001, J);

        // 2. 订阅与发布
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&HighPrecisionAdrcNode::odom_callback, this, std::placeholders::_1));

        wrench_pub_ = this->create_publisher<geometry_msgs::msg::Wrench>("/cmd_wrench_body", 10);
        eso_plot_pub_ = this->create_publisher<std_msgs::msg::Float64>("/plot/eso_dist", 10);

        RCLCPP_INFO(this->get_logger(), "ACFly-Style ESO Node Started.");
    }

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        Eigen::Quaterniond q_meas(msg->pose.pose.orientation.w,
                                  msg->pose.pose.orientation.x,
                                  msg->pose.pose.orientation.y,
                                  msg->pose.pose.orientation.z);

        // 获取上次的控制指令 (假设由其他控制器计算)
        Eigen::Vector3d last_tau(0, 0, 0);

        // 3. ESO 更新
        eso_->update(q_meas, last_tau);

        // 4. 计算相位超前补偿后的扰动
        // T_lead 建议设定在 0.02 到 0.04 之间
        Eigen::Vector3d dist_acc = eso_->get_disturbance();

        // 5. 发布给 PlotJuggler 对比
        // 注意：模拟器中发布的真值是力矩(Nm)，ESO观测的是加速度(rad/s^2)
        // 为了在 PlotJuggler 中重合，我们将 ESO 观测值乘回 J 还原为力矩维度
        auto plot_msg = std_msgs::msg::Float64();
        plot_msg.data = dist_acc.y(); //* 0.1; // 只看 Pitch 轴，乘以 J_y=0.1 对齐量纲
        eso_plot_pub_->publish(plot_msg);
    }

    std::unique_ptr<AttitudeESO> eso_;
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