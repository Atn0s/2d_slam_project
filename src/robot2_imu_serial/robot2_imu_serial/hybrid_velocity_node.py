"""
混合速度控制节点：支持边走边转（时分复用）
策略：快速切换 F/L/R 指令，模拟同时前进和转向
"""
import threading
import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class HybridVelocityNode(Node):
    def __init__(self):
        super().__init__('hybrid_velocity_node')
        
        # 串口参数
        self.declare_parameter('port', '/dev/rfcomm0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('timeout_ms', 200)
        self.declare_parameter('endline', '\n')
        self.declare_parameter('print_tx', False)
        
        # !! 速度阈值
        self.declare_parameter('lin_threshold', 0.015)
        self.declare_parameter('ang_threshold', 0.08)
        
        # !! 混合模式参数（关键）
        self.declare_parameter('hybrid_mode', True)          # 启用混合模式
        self.declare_parameter('forward_ratio', 0.7)         # 前进时间占比 70%
        self.declare_parameter('turn_ratio', 0.3)            # 转向时间占比 30%
        self.declare_parameter('cycle_time', 0.5)            # 周期时间 0.5 秒
        
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('send_frequency', 20.0)
        
        # 方向反转
        self.declare_parameter('invert_forward', False)
        self.declare_parameter('invert_turn', False)

        # 打开串口
        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baudrate').get_parameter_value().integer_value
        timeout_ms = self.get_parameter('timeout_ms').get_parameter_value().integer_value

        try:
            self.ser = serial.Serial(port=port, baudrate=baud, timeout=timeout_ms/1000.0)
            self.get_logger().info(f'混合速度控制串口已打开: {port} @ {baud} baud')
        except Exception as e:
            self.get_logger().fatal(f'打开串口失败: {e}')
            raise
        
        self.ser_lock = threading.Lock()

        # 状态变量
        self.last_twist = Twist()
        self.last_twist_time = 0.0
        self.last_cmd = 'S'
        
        # !! 混合模式状态
        self.cycle_start_time = time.time()
        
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
            return
        
        # 获取原始速度
        lin_x = self.last_twist.linear.x
        ang_z = self.last_twist.angular.z
        
        # 决策指令
        cmd = self.decide_cmd_hybrid(lin_x, ang_z)
        
        # 发送指令
        self.send_cmd(cmd, force=False)

    def decide_cmd_hybrid(self, lin_x: float, ang_z: float) -> str:
        """
        混合模式决策：时分复用前进和转向
        
        策略：
        - 如果需要前进 + 转向 → 快速交替 F 和 L/R
        - 周期：0.5 秒
        - 前进占 70%（0.35 秒），转向占 30%（0.15 秒）
        """
        lin_thr = float(self.get_parameter('lin_threshold').value)
        ang_thr = float(self.get_parameter('ang_threshold').value)
        hybrid_mode = bool(self.get_parameter('hybrid_mode').value)
        forward_ratio = float(self.get_parameter('forward_ratio').value)
        cycle_time = float(self.get_parameter('cycle_time').value)
        inv_f = bool(self.get_parameter('invert_forward').value)
        inv_t = bool(self.get_parameter('invert_turn').value)
        
        # 判断运动模式
        need_forward = abs(lin_x) >= lin_thr
        need_turn = abs(ang_z) >= ang_thr
        
        # ==================== 纯运动（不混合）====================
        # 1. 静止
        if not need_forward and not need_turn:
            return 'S'
        
        # 2. 纯前进
        if need_forward and not need_turn:
            return 'F' if (lin_x > 0) != inv_f else 'B'
        
        # 3. 纯转向
        if not need_forward and need_turn:
            if ang_z > 0:
                return 'L' if not inv_t else 'R'
            else:
                return 'R' if not inv_t else 'L'
        
        # ==================== 混合运动（前进 + 转向）====================
        if need_forward and need_turn and hybrid_mode:
            # 计算当前周期内的相位
            elapsed = (time.time() - self.cycle_start_time) % cycle_time
            phase = elapsed / cycle_time  # 0.0 ~ 1.0
            
            # 根据相位决定当前指令
            if phase < forward_ratio:
                # 前进阶段（70% 时间）
                cmd = 'F' if (lin_x > 0) != inv_f else 'B'
            else:
                # 转向阶段（30% 时间）
                if ang_z > 0:
                    cmd = 'L' if not inv_t else 'R'
                else:
                    cmd = 'R' if not inv_t else 'L'
            
            if self.get_parameter('print_tx').value:
                self.get_logger().info(
                    f'混合模式: lin={lin_x:+.3f}, ang={ang_z:+.3f} | '
                    f'相位={phase:.2f} → {cmd}'
                )
            
            return cmd
        
        # 默认：前进优先
        return 'F' if (lin_x > 0) != inv_f else 'B'

    def send_cmd(self, cmd: str, force: bool = False):
        """发送指令到下位机"""
        if not force and cmd == self.last_cmd:
            return
        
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
    node = HybridVelocityNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()