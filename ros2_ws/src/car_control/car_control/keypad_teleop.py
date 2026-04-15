import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import evdev
import threading
import time

# 根据您的evtest结果更新/确认键码
KEY_UP    = 103
KEY_DOWN  = 108
KEY_LEFT  = 105
KEY_RIGHT = 106
KEY_STOP  = 28  # OK/Enter键

class KeypadTeleopNode(Node):
    def __init__(self):
        super().__init__('keypad_teleop_node')
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.declare_parameter('linear_speed', 1.0)
        self.declare_parameter('angular_speed', 8.0)
        self.declare_parameter('device_path', '/dev/input/by-id/usb-WCHCN_USB_Composite_Device-event-kbd') # 将默认值改为小键盘

        self.linear_speed = self.get_parameter('linear_speed').get_parameter_value().double_value
        self.angular_speed = self.get_parameter('angular_speed').get_parameter_value().double_value
        device_path = self.get_parameter('device_path').get_parameter_value().string_value

        self.key_states = {'up': False, 'down': False, 'left': False, 'right': False, 'stop': False}

        try:
            self.device = evdev.InputDevice(device_path)
            self.get_logger().info(f"成功打开键盘设备: {self.device.name}")
        except Exception as e:
            self.get_logger().error(f"无法打开设备 {device_path}: {e}")
            rclpy.shutdown()
            return
            
        self.listener_thread = threading.Thread(target=self.listen_keypad_loop)
        self.listener_thread.daemon = True
        self.listener_thread.start()

        self.publisher_timer = self.create_timer(0.1, self.publish_loop)
        self.get_logger().info("小键盘遥控节点已启动。")

    def listen_keypad_loop(self):
        try:
            for event in self.device.read_loop():
                if event.type == evdev.ecodes.EV_KEY:
                    key_event = evdev.categorize(event)
                    # 只处理按下和松开事件
                    if key_event.keystate == key_event.key_down or key_event.keystate == key_event.key_up:
                        is_down = key_event.keystate == key_event.key_down

                        if key_event.scancode == KEY_UP:
                            self.key_states['up'] = is_down
                        elif key_event.scancode == KEY_DOWN:
                            self.key_states['down'] = is_down
                        elif key_event.scancode == KEY_LEFT:
                            self.key_states['left'] = is_down
                        elif key_event.scancode == KEY_RIGHT:
                            self.key_states['right'] = is_down
                        elif key_event.scancode == KEY_STOP:
                            self.key_states['stop'] = is_down
        except Exception as e:
            self.get_logger().error(f"键盘监听线程出错: {e}")

    def publish_loop(self):
        twist = Twist()
        
        # 增加OK键优先刹车逻辑
        if self.key_states['stop']:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
        else:
            if self.key_states['up']:
                twist.linear.x = self.linear_speed
            elif self.key_states['down']:
                twist.linear.x = -self.linear_speed
            else:
                twist.linear.x = 0.0

            if self.key_states['left']:
                twist.angular.z = self.angular_speed
            elif self.key_states['right']:
                twist.angular.z = -self.angular_speed
            else:
                twist.angular.z = 0.0

        self.publisher_.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = KeypadTeleopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()