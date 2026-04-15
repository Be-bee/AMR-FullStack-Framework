import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sys
import termios
import tty
import select
import time

class SimpleKeyboardControlNode(Node):
    def __init__(self):
        super().__init__('simple_keyboard_control_node')
        self.publisher_ = self.create_publisher(String, '/car_cmd', 10)
        
        self.declare_parameter('rpm_speed', 100)
        self.declare_parameter('turn_rpm_speed', 60)
        
        self.speed = self.get_parameter('rpm_speed').get_parameter_value().integer_value
        self.turn_speed = self.get_parameter('turn_rpm_speed').get_parameter_value().integer_value

        self.get_logger().info('Simple Direct Keyboard Controller Started.')
        self.get_logger().info(f'Forward/Backward RPM: {self.speed}, Turn RPM: {self.turn_speed}')
        self.get_logger().info('Use i, m, j, l, k keys. Press Ctrl+C to quit.')
        
        self.last_command = ""

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1) # 0.1秒超时
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = None
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        return key

    def run(self):
        while rclpy.ok():
            key = self.get_key()
            command = ""

            # --- 核心逻辑修正 ---
            if key:
                if key == 'i':
                    command = f"V{self.speed},{self.speed}"
                elif key == 'm':
                    command = f"V{-self.speed},{-self.speed}"
                elif key == 'j':
                    command = f"V{-self.turn_speed},{self.turn_speed}"
                elif key == 'l':
                    command = f"V{self.turn_speed},{-self.turn_speed}"
                elif key == 'k' or key == ' ':
                    command = "V0,0"
                elif key == '\x03': # Ctrl+C
                    break
                else: # 任何其他按键也视为停止
                    command = "V0,0"
            else:
                # 如果 get_key() 返回 None (超时，意味着松手了)，则指令为停止
                command = "V0,0"
            
            # 只有在指令变化时才发布
            if command != self.last_command:
                msg = String()
                msg.data = command
                self.publisher_.publish(msg)
                self.get_logger().info(f"Command Sent: {command}")
                self.last_command = command
            
            time.sleep(0.05)

def main(args=None):
    global settings
    # 检查是否在交互式终端中运行
    if not sys.stdin.isatty():
        print("Not a tty. The keyboard control node requires an interactive terminal.")
        return

    settings = termios.tcgetattr(sys.stdin)
    
    rclpy.init(args=args)
    node = SimpleKeyboardControlNode()
    
    try:
        node.run()
    except Exception as e:
        print(f"An exception occurred: {e}")
    finally:
        # 在关闭前发布一个最终的停止指令
        stop_msg = String()
        stop_msg.data = "V0,0"
        if rclpy.ok() and node.publisher_ is not None:
             node.publisher_.publish(stop_msg)
             node.get_logger().info('Node stopped. Sent final stop command.')
        
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
        # 恢复终端设置
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

if __name__ == '__main__':
    main()