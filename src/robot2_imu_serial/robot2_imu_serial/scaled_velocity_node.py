import threading
import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class ScaledVelocityNode(Node):
    def __init__(self):
        super().__init__('scaled_velocity_node')
        
        # 串口参数
        self.declare_parameter('port', '/dev/rfcomm0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('timeout_ms', 200)
        self.declare_parameter('endline', '\n')
        self.declare_parameter('print_tx', False)
        
        # !! RPP 优化参数（关键）
        self.declare_parameter('lin_threshold', 0.015)       # !! 0.008 → 0.015（提高阈值）
        self.declare_parameter('ang_threshold', 0.08)        # !! 0.03 → 0.08（更高角度阈值）
        self.declare_parameter('ang_priority', 0.20)         # !! 0.10 → 0.20（U 形弯优先转向）
        
        # !! 稳定器参数（RPP 输出更稳定）
        self.declare_parameter('stable_count', 2)            # !! 3 → 2（减少延迟）
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('send_frequency', 20.0)       # 20 Hz
        
        # 方向反转
        self.declare_parameter('invert_forward', False)
        self.declare_parameter('invert_turn', False)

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

        # !! 状态变量
        self.last_twist = Twist()
        self.last_twist_time = 0.0
        self.last_cmd = 'S'
        
        # !! 方向积累器（关键：防止抖动）
        self.direction_history = []  # 存储最近 N 次的方向决策
        
        # cmd_vel 订阅
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.on_twist, 10)
        
        # 定时发送指令
        send_freq = float(self.get_parameter('send_frequency').value)
        self.timer = self.create_timer(1.0 / send_freq, self.on_timer)

    def destroy_node(self):
        try:
            if self.ser and self.ser.is_open:
                self.send_cmd('S', force=True)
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
        """定时器：决策和发送指令"""
        now = time.time()
        timeout = float(self.get_parameter('cmd_timeout').value)
        
        # 超时检查
        if now - self.last_twist_time > timeout:
            self.send_cmd('S', force=True)
            self.direction_history.clear()
            return
        
        # 获取原始速度
        lin_x = self.last_twist.linear.x
        ang_z = self.last_twist.angular.z
        
        # !! 添加详细日志（调试用）
        if self.get_parameter('print_tx').value:
            self.get_logger().info(
                f'Recv: lin={lin_x:+.4f}, ang={ang_z:+.4f} | '
                f'History: {self.direction_history}'
            )
        
        # 决策指令
        cmd = self.decide_cmd_stable(lin_x, ang_z)
        
        # 发送指令
        self.send_cmd(cmd, force=False)

    def decide_cmd_stable(self, lin_x: float, ang_z: float) -> str:
        """
        稳定的指令决策（修复版）
        """
        lin_thr = float(self.get_parameter('lin_threshold').value)
        ang_thr = float(self.get_parameter('ang_threshold').value)
        ang_pri = float(self.get_parameter('ang_priority').value)
        stable_count = int(self.get_parameter('stable_count').value)
        inv_f = bool(self.get_parameter('invert_forward').value)
        inv_t = bool(self.get_parameter('invert_turn').value)
        
        # ==================== 方向判断（修复版）====================
        direction = None
        
        # 1. 静止判断
        if abs(lin_x) < lin_thr and abs(ang_z) < ang_thr:
            direction = 'S'
            if self.get_parameter('print_tx').value:
                self.get_logger().info(f'  → 静止 (lin={abs(lin_x):.4f}, ang={abs(ang_z):.4f})')
        
        # 2. 强制转向（角速度超过优先阈值）
        elif abs(ang_z) >= ang_pri:
            if ang_z > 0:
                direction = 'L' if not inv_t else 'R'
            else:
                direction = 'R' if not inv_t else 'L'
            
            if self.get_parameter('print_tx').value:
                self.get_logger().info(f'  → 强制转向 {direction} (ang={abs(ang_z):.4f}>={ang_pri})')
            
            # !! 紧急转向：立即返回
            return direction
        
        # 3. 纯转向（线速度小，角速度大）
        elif abs(lin_x) < lin_thr and abs(ang_z) >= ang_thr:
            if ang_z > 0:
                direction = 'L' if not inv_t else 'R'
            else:
                direction = 'R' if not inv_t else 'L'
            
            if self.get_parameter('print_tx').value:
                self.get_logger().info(f'  → 纯转向 {direction} (lin={abs(lin_x):.4f}, ang={abs(ang_z):.4f})')
        
        # 4. 前进/后退（线速度占主导）
        elif abs(lin_x) >= lin_thr:
            # !! 修复逻辑
            if lin_x > 0:
                direction = 'F' if not inv_f else 'B'    # 前进
            else:
                direction = 'B' if not inv_f else 'F'    # 后退
            
            if self.get_parameter('print_tx').value:
                self.get_logger().info(f'  → 前进/后退 {direction} (lin={lin_x:+.4f})')
        
        # 5. 默认：保持上一个指令
        else:
            direction = self.last_cmd
            if self.get_parameter('print_tx').value:
                self.get_logger().info(f'  → 保持 {direction}')
        
        # ==================== 方向积累器（防抖）====================
        self.direction_history.append(direction)
        
        if len(self.direction_history) > stable_count:
            self.direction_history.pop(0)
        
        if len(self.direction_history) == stable_count:
            counts = {}
            for d in self.direction_history:
                counts[d] = counts.get(d, 0) + 1
            
            max_count = max(counts.values())
            max_direction = [d for d, c in counts.items() if c == max_count][0]
            
            # 多数决策
            if max_count > stable_count * 0.5:
                if self.get_parameter('print_tx').value:
                    self.get_logger().info(f'  → 稳定决策: {max_direction} ({max_count}/{stable_count})')
                return max_direction
            else:
                if self.get_parameter('print_tx').value:
                    self.get_logger().info(f'  → 不稳定，保持: {self.last_cmd}')
                return self.last_cmd
        else:
            if self.get_parameter('print_tx').value:
                self.get_logger().info(f'  → 积累中 ({len(self.direction_history)}/{stable_count}), 保持: {self.last_cmd}')
            return self.last_cmd

    def send_cmd(self, cmd: str, force: bool = False):
        """发送指令到下位机（带去抖）"""
        # 指令去抖：只有变化时才发送
        if not force and cmd == self.last_cmd:
            return
        
        # 打印切换日志
        if cmd != self.last_cmd:
            self.get_logger().info(f'指令切换: {self.last_cmd} → {cmd}')
        
        self.last_cmd = cmd
        
        endline = self.get_parameter('endline').value
        
        try:
            with self.ser_lock:
                if self.ser and self.ser.is_open:
                    self.ser.write((cmd + endline).encode('ascii'))
        except Exception as e:
            self.get_logger().warn(f'串口发送失败: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = ScaledVelocityNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()