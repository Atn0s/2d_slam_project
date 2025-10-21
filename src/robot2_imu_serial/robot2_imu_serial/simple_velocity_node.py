import threading
import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class SimpleVelocityNode(Node):
    def __init__(self):
        super().__init__('simple_velocity_node')
        
        # 串口参数
        self.declare_parameter('port', '/dev/rfcomm0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('timeout_ms', 200)
        self.declare_parameter('endline', '\n')
        self.declare_parameter('print_tx', True)
        
        # 速度参数
        self.declare_parameter('lin_deadband', 0.01)         # 线速度死区（m/s）
        self.declare_parameter('ang_deadband', 0.01)         # 角速度死区（rad/s）
        self.declare_parameter('ang_turn_priority', 0.20)    # 原地转向阈值（rad/s）
        self.declare_parameter('cmd_timeout', 0.5)           # 指令超时（秒）
        self.declare_parameter('send_frequency', 10.0)       # 发送频率（Hz）
        
        # 方向反转
        self.declare_parameter('invert_forward', False)      # 反转前进/后退
        self.declare_parameter('invert_turn', False)         # 反转左转/右转

        # 打开串口
        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baudrate').get_parameter_value().integer_value
        timeout_ms = self.get_parameter('timeout_ms').get_parameter_value().integer_value

        try:
            self.ser = serial.Serial(port=port, baudrate=baud, timeout=timeout_ms/1000.0)
            self.get_logger().info(f'速度控制串口已打开: {port} @ {baud} baud')
        except Exception as e:
            self.get_logger().fatal(f'打开串口失败: {e}')
            raise
        
        self.ser_lock = threading.Lock()

        # cmd_vel 订阅
        self.last_twist = Twist()
        self.last_twist_time = 0.0
        self.last_cmd = 'S'  # 记录上一条指令（用于去抖）
        
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.on_twist, 10)
        
        # 定时发送速度指令
        send_freq = float(self.get_parameter('send_frequency').value)
        self.timer = self.create_timer(1.0 / send_freq, self.on_timer)

    def destroy_node(self):
        try:
            if self.ser and self.ser.is_open:
                # 停车指令
                self.send_cmd('S')
                time.sleep(0.1)
                self.ser.close()
                self.get_logger().info('串口已关闭')
        except Exception:
            pass
        super().destroy_node()

    def on_twist(self, msg: Twist):
        """接收 /cmd_vel 消息"""
        self.last_twist.linear.x = msg.linear.x
        self.last_twist.angular.z = msg.angular.z
        self.last_twist_time = time.time()

    def on_timer(self):
        """定时器：发送速度指令"""
        now = time.time()
        timeout = float(self.get_parameter('cmd_timeout').value)
        
        # 超时检查：停车
        if now - self.last_twist_time > timeout:
            self.send_cmd('S')
            return
        
        # 获取当前速度
        lin_x = self.last_twist.linear.x
        ang_z = self.last_twist.angular.z
        
        # 决策指令
        cmd = self.decide_cmd(lin_x, ang_z)
        
        # 发送指令
        self.send_cmd(cmd)

    def decide_cmd(self, lin_x: float, ang_z: float) -> str:
        """
        根据线速度和角速度决定指令
        
        优先级：
        1. 静止 → S
        2. 纯转向（线速度=0，角速度>0）→ L/R
        3. 强制原地转向（角速度 >= 阈值）→ L/R
        4. 纯前进/后退（角速度较小）→ F/B
        
        Args:
            lin_x: 线速度（m/s）
            ang_z: 角速度（rad/s）
            
        Returns:
            指令字符：'F'/'B'/'L'/'R'/'S'
        """
        lin_db = float(self.get_parameter('lin_deadband').value)
        ang_db = float(self.get_parameter('ang_deadband').value)
        ang_pri = float(self.get_parameter('ang_turn_priority').value)
        inv_f = bool(self.get_parameter('invert_forward').value)
        inv_t = bool(self.get_parameter('invert_turn').value)
        
        # 死区处理
        if abs(lin_x) < lin_db:
            lin_x = 0.0
        if abs(ang_z) < ang_db:
            ang_z = 0.0
        
        # 情况 1：静止
        if lin_x == 0.0 and ang_z == 0.0:
            return 'S'
        
        # 情况 2：纯转向（线速度为 0，角速度 > 0）
        if lin_x == 0.0 and abs(ang_z) > 0.0:
            if ang_z > 0:
                return 'R' if inv_t else 'L'
            else:
                return 'L' if inv_t else 'R'
        
        # 情况 3：强制原地转向（角速度 >= 阈值，即使有线速度）
        if abs(ang_z) >= ang_pri:
            if ang_z > 0:
                return 'R' if inv_t else 'L'
            else:
                return 'L' if inv_t else 'R'
        
        # 情况 4：纯前进/后退（角速度在死区或很小）
        if abs(lin_x) > 0.0:
            if lin_x > 0:
                return 'B' if inv_f else 'F'
            else:
                return 'F' if inv_f else 'B'
        
        # 默认停止
        return 'S'

    def send_cmd(self, cmd: str):
        """
        发送指令到下位机（带去抖）
        
        Args:
            cmd: 指令字符 'F'/'B'/'L'/'R'/'S'
        """
        # 去抖：只有指令变化时才发送
        if cmd == self.last_cmd:
            return
        
        self.last_cmd = cmd
        
        endline = self.get_parameter('endline').value
        print_tx = bool(self.get_parameter('print_tx').value)
        
        try:
            with self.ser_lock:
                if self.ser and self.ser.is_open:
                    self.ser.write((cmd + endline).encode('ascii'))
                    if print_tx:
                        self.get_logger().info(f'TX: {cmd}')
        except Exception as e:
            self.get_logger().warn(f'串口发送失败: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = SimpleVelocityNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()