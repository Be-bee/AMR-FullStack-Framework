#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/twist.hpp" // (虽然包含了，但这个版本没用到Twist)
#include "smartcar_interfaces/msg/car_status.hpp" // 你的自定义消息
#include <boost/asio.hpp>
#include <thread>
#include <nlohmann/json.hpp> // 用于解析JSON
#include <cmath>
#include <termios.h>
#include <unistd.h> 

using boost::asio::io_service;
using boost::asio::serial_port;
using boost::asio::serial_port_base;
using json = nlohmann::json;

class BaseControllerNode : public rclcpp::Node
{
public:
    BaseControllerNode() : Node("base_controller_node"), io_(), serial_(io_)
    {

        // 1. 初始化ROS的发布者 (发布解析后的状态)
        status_publisher_ = this->create_publisher<smartcar_interfaces::msg::CarStatus>("/car_status", 10);

        // 2. 初始化ROS的订阅者 (接收来自上层的指令)
        command_subscription_ = this->create_subscription<std_msgs::msg::String>(
            "/car_cmd", 10,
            std::bind(&BaseControllerNode::command_callback, this, std::placeholders::_1));

        // 3. 尝试打开串口
        try {
            serial_.open("/dev/ttyTHS1"); // 串口设备号
            serial_.set_option(serial_port_base::baud_rate(115200));
            serial_.set_option(serial_port_base::character_size(8));
            serial_.set_option(serial_port_base::parity(serial_port_base::parity::none));
            serial_.set_option(serial_port_base::stop_bits(serial_port_base::stop_bits::one));
            serial_.set_option(serial_port_base::flow_control(serial_port_base::flow_control::none));
            RCLCPP_INFO(this->get_logger(), "串口已打开: /dev/ttyTHS1");
            tcflush(serial_.lowest_layer().native_handle(), TCIFLUSH); // 清空串口缓冲区
        } catch (std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "串口打开失败: %s", e.what());
            rclcpp::shutdown();
            return;
        }

        // 4. 启动一个独立的线程专门用于读取串口数据
        reader_thread_ = std::thread([this]() { read_serial_loop(); });
        RCLCPP_INFO(this->get_logger(), "基础控制器已启动。");
    }

    ~BaseControllerNode()
    {
        if (reader_thread_.joinable())
        {
            reader_thread_.join();
        }
    }

private:
    // 订阅者的回调函数：接收指令并写入串口
    void command_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        if (!serial_.is_open()) return;

        try {
            // 你的 STM32 (Parse_USART2_Command) 接收带换行的字符串
            std::string command = msg->data + "\r\n"; 
            boost::asio::write(serial_, boost::asio::buffer(command));
        } catch (std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "写入串口失败: %s", e.what());
        }
    }

    // 独立线程的执行函数：循环读取串口数据、解析并发布
    void read_serial_loop()
    {
        char buf[256];
        std::string recv_buffer; // 用于拼接不完整的串口数据

        while (rclcpp::ok() && serial_.is_open()) {
            try {
                size_t n = serial_.read_some(boost::asio::buffer(buf));
                if (n > 0) {
                    recv_buffer.append(buf, n);
                    size_t pos;
                    // 按行 \n 分割
                    while ((pos = recv_buffer.find('\n')) != std::string::npos) {
                        std::string line = recv_buffer.substr(0, pos);
                        recv_buffer.erase(0, pos + 1);

                        // 清理 \r (如果存在)
                        if (!line.empty() && line.back() == '\r') {
                            line.pop_back();
                        }
                        
                        if (line.empty()) {
                            continue;
                        }

                        // 尝试解析 JSON
                        try {
                            json j = json::parse(line);
                            auto status_msg = smartcar_interfaces::msg::CarStatus();
                            
                            // 你的原始 main.c 发送的字段
                            status_msg.a_rpm      = j["A_rpm"];
                            status_msg.a_target   = j["A_target"];
                            status_msg.b_rpm      = j["B_rpm"];
                            status_msg.b_target   = j["B_target"];
                            status_msg.voltage    = j["V"];
                            status_msg.pulse_a    = j["pulseA"];
                            status_msg.pulse_b    = j["pulseB"];
                            
                            status_msg.header.stamp = this->get_clock()->now();
                            status_msg.header.frame_id = "base_link"; // (或者你使用的 odom 坐标系)
                            
                            status_publisher_->publish(status_msg);
                            
                        } catch (std::exception &e) {
                            RCLCPP_WARN(this->get_logger(), "解析JSON失败: %s | 原始数据: %s", e.what(), line.c_str());
                        }
                    }
                }
            } catch (std::exception &e) {
                RCLCPP_ERROR(this->get_logger(), "读取串口失败: %s", e.what());
                break;
            }
        }
    }

    io_service io_;
    serial_port serial_;
    std::thread reader_thread_;
    rclcpp::Publisher<smartcar_interfaces::msg::CarStatus>::SharedPtr status_publisher_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_subscription_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BaseControllerNode>());
    rclcpp::shutdown();
    return 0;
}