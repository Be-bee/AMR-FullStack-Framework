#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "smartcar_interfaces/msg/car_status.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;
using smartcar_interfaces::msg::CarStatus;

class FusionNode : public rclcpp::Node
{
public:
    FusionNode() : Node("fusion_node")
    {
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data_raw", 10, std::bind(&FusionNode::imu_callback, this, std::placeholders::_1));
        car_status_sub_ = this->create_subscription<CarStatus>(
            "/car_status", 10, std::bind(&FusionNode::motor_callback, this, std::placeholders::_1));

        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        x_ = 0.0;
        y_ = 0.0;
        yaw_ = 0.0; 
        last_pulse_a_ = 0;
        last_pulse_b_ = 0;
        first_motor_message_ = true;
        first_motor_time_ = true;
        
        RCLCPP_INFO(this->get_logger(), "融合节点已启动");
    }

private:
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        rclcpp::Time now = this->get_clock()->now();
        tf2::Quaternion q(
            msg->orientation.x,
            msg->orientation.y,
            msg->orientation.z,
            msg->orientation.w
        );
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);

        yaw_ = yaw;
        imu_angular_velocity_z_ = msg->angular_velocity.z;
        last_imu_time_ = now;
    }

    void motor_callback(const CarStatus::SharedPtr msg)
    {
        rclcpp::Time now = this->get_clock()->now();
        
        // ⚠️ 编码器参数 (500线×4倍频×30减速比 = 60000脉冲/轮转)
        const double encoder_resolution = 500.0;
        const double quadrature_multiplier = 4.0;
        const double gear_ratio = 30.0;
        const double wheel_radius = 0.033;
        const double wheel_base = 0.16;
        
        const double pulses_per_motor_rev = encoder_resolution * quadrature_multiplier;
        const double pulses_per_wheel_rev = pulses_per_motor_rev * gear_ratio;
        const double distance_per_pulse = (2.0 * M_PI * wheel_radius) / pulses_per_wheel_rev;

        // 计算时间间隔
        double dt = 0.05; // 默认值
        if (!first_motor_time_) {
            dt = (now - last_motor_time_).seconds();
            //  放宽上限，增加容错
            if (dt <= 0.001 || dt > 1.0) {  // 最小1ms，最大1秒
                RCLCPP_WARN(this->get_logger(), "异常dt: %.3f秒，跳过本次", dt);
                last_motor_time_ = now;
                return;
            }
        }

        first_motor_time_ = false;
        last_motor_time_ = now;

        if (first_motor_message_)
        {
            last_pulse_a_ = msg->pulse_a;
            last_pulse_b_ = msg->pulse_b;
            first_motor_message_ = false;
            return;
        }

        // 计算脉冲增量
        int32_t delta_pulse_a = msg->pulse_a - last_pulse_a_;
        int32_t delta_pulse_b = msg->pulse_b - last_pulse_b_;

        // 转换为距离
        double dist_left = delta_pulse_a * distance_per_pulse;
        double dist_right = delta_pulse_b * distance_per_pulse;

        // 计算车体位移
        double delta_s = (dist_right + dist_left) / 2.0;
        double delta_theta = (dist_right - dist_left) / wheel_base;

        // 更新位姿 (使用IMU的yaw)
        x_ += delta_s * cos(yaw_); 
        y_ += delta_s * sin(yaw_);

        last_pulse_a_ = msg->pulse_a;
        last_pulse_b_ = msg->pulse_b;
        
        // 计算速度
        double linear_velocity_from_rpm = (msg->b_rpm + msg->a_rpm) / 2.0 * (2.0 * M_PI / 60.0) * wheel_radius;
        double angular_velocity_from_imu = imu_angular_velocity_z_;

        // 发布 odom
        auto odom_msg = nav_msgs::msg::Odometry();
        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_footprint";

        odom_msg.pose.pose.position.x = x_;
        odom_msg.pose.pose.position.y = y_;
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw_);
        odom_msg.pose.pose.orientation = tf2::toMsg(q);

        odom_msg.twist.twist.linear.x = linear_velocity_from_rpm;
        odom_msg.twist.twist.angular.z = angular_velocity_from_imu;
        
        odom_pub_->publish(odom_msg);

        // 发布 TF
        geometry_msgs::msg::TransformStamped odom_tf;
        odom_tf.header.stamp = now;
        odom_tf.header.frame_id = "odom";
        odom_tf.child_frame_id = "base_footprint";
        odom_tf.transform.translation.x = x_;
        odom_tf.transform.translation.y = y_;
        odom_tf.transform.rotation = odom_msg.pose.pose.orientation;

        tf_broadcaster_->sendTransform(odom_tf);
    }

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<CarStatus>::SharedPtr car_status_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    double x_, y_, yaw_;
    int32_t last_pulse_a_, last_pulse_b_;
    bool first_motor_message_;
    bool first_motor_time_;
    rclcpp::Time last_motor_time_;
    rclcpp::Time last_imu_time_;
    double imu_angular_velocity_z_ = 0.0;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FusionNode>());
    rclcpp::shutdown();
    return 0;
}
