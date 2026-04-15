#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "smartcar_interfaces/msg/car_status.hpp"
#include <chrono>
#include <cmath>

using std::placeholders::_1;

class CarStatusToJoint : public rclcpp::Node
{
public:
    CarStatusToJoint()
    : Node("car_status_to_joint"), left_pos_(0.0), right_pos_(0.0)
    {
        joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

        car_status_sub_ = this->create_subscription<smartcar_interfaces::msg::CarStatus>(
            "/car_status", 10, std::bind(&CarStatusToJoint::callback, this, _1));

        last_time_ = this->now();
    }

private:
    void callback(const smartcar_interfaces::msg::CarStatus::SharedPtr msg)
    {
        rclcpp::Time now = this->now();
        double dt = (now - last_time_).seconds();

        // 增加一个简单的dt检查，防止dt为0或过大导致积分错误
        if (dt <= 0.0 || dt > 0.5) {
            last_time_ = now;
            return;
        }

        last_time_ = now;

        // 将 a_rpm, b_rpm 转换成 rad/s
        double left_speed = msg->a_rpm * 2.0 * M_PI / 60.0;
        double right_speed = msg->b_rpm * 2.0 * M_PI / 60.0;

        // 积分得到车轮角度
        left_pos_ += left_speed * dt;
        right_pos_ += right_speed * dt;

        // 发布 JointState
        sensor_msgs::msg::JointState js;
        js.header.stamp = now;
        js.header.frame_id = "base_link"; 
        js.name = {"left_wheel_joint", "right_wheel_joint"};
        js.position = {left_pos_, right_pos_};
        js.velocity = {left_speed, right_speed};

        joint_pub_->publish(js);
    }

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Subscription<smartcar_interfaces::msg::CarStatus>::SharedPtr car_status_sub_;
    rclcpp::Time last_time_;
    double left_pos_;
    double right_pos_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CarStatusToJoint>());
    rclcpp::shutdown();
    return 0;
}
