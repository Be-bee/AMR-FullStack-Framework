#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"
#include <cmath>
#include <string>

using namespace std::chrono_literals;

class VelocityControllerNode : public rclcpp::Node
{
public:
    VelocityControllerNode() : Node("velocity_controller_node")
    {
        this->declare_parameter<double>("wheel_base", 0.16);
        this->declare_parameter<double>("wheel_radius", 0.033);
        this->declare_parameter<int>("control_frequency", 20);

        wheel_base_ = this->get_parameter("wheel_base").as_double();
        wheel_radius_ = this->get_parameter("wheel_radius").as_double();
        int control_frequency = this->get_parameter("control_frequency").as_int();

        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, std::bind(&VelocityControllerNode::cmd_vel_callback, this, std::placeholders::_1));

        car_cmd_pub_ = this->create_publisher<std_msgs::msg::String>("/car_cmd", 10);

        auto control_period = std::chrono::milliseconds(1000 / control_frequency);
        timer_ = this->create_wall_timer(control_period, std::bind(&VelocityControllerNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "速度控制器已启动，控制频率: %d Hz", control_frequency);
    }

private:
    double target_linear_v_ = 0.0;
    double target_angular_w_ = 0.0;
    double wheel_base_, wheel_radius_;

    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        target_linear_v_ = msg->linear.x;
        target_angular_w_ = msg->angular.z;
    }

    void control_loop()
    {
        // 停车条件
        if (std::abs(target_linear_v_) < 1e-3 && std::abs(target_angular_w_) < 1e-3)
        {
            // 确保发送停车指令
            std_msgs::msg::String command_msg;
            command_msg.data = "V0,0";
            car_cmd_pub_->publish(command_msg);
            
            //  清空目标速度，避免累积误差
            target_linear_v_ = 0.0;
            target_angular_w_ = 0.0;
            return;
        }

        double v = target_linear_v_;
        double w = target_angular_w_;

        // 转换为左右轮速度
        double v_left = v - (w * wheel_base_ / 2.0);
        double v_right = v + (w * wheel_base_ / 2.0);

        // 转换为 rpm
        int rpm_a = static_cast<int>((v_left / wheel_radius_) * 60.0 / (2.0 * M_PI));
        int rpm_b = static_cast<int>((v_right / wheel_radius_) * 60.0 / (2.0 * M_PI));

        // 限制最大值
        rpm_a = std::clamp(rpm_a, -1000, 1000);
        rpm_b = std::clamp(rpm_b, -1000, 1000);

        std_msgs::msg::String command_msg;
        command_msg.data = "V" + std::to_string(rpm_a) + "," + std::to_string(rpm_b);
        car_cmd_pub_->publish(command_msg);
    }

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr car_cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VelocityControllerNode>());
    rclcpp::shutdown();
    return 0;
}
