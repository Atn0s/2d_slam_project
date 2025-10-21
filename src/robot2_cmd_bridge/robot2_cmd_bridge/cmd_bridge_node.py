import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class CmdBridgeNode(Node):
    def __init__(self):
        super().__init__('cmd_bridge_node')
        # 参数
        self.declare_parameter('port', '/dev/rfcomm0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('lin_deadband', 0.05)          # m/s
        self.declare_parameter('ang_deadband', 0.10)          # rad/s
        self.declare_parameter('ang_turn_priority', 0.4)      # rad/s，超过则优先原地转
        self.declare_parameter('cmd_timeout', 0.3)            # s，无新命令即S
        self.declare_parameter('keepalive_hz', 2.0)           # 心跳频率，<=0关闭
        self.declare_parameter('invert_forward', False)       # 翻转 F/B
        self.declare_parameter('invert_turn', False)          # 翻转 L/R
        self.declare_parameter('endline', '\n')               # 串口终止符
        self.declare_parameter('print_tx', False)             # 是否在终端打印下发指令

        self.endline = self.get_parameter('endline').value
        self.print_tx = bool(self.get_parameter('print_tx').value)

        port = self.get_parameter('port').value
        baud = int(self.get_parameter('baudrate').value)
        self.ser = None
        self._open_serial(port, baud)

        self.last_twist_time = 0.0
        self.last_send_time = 0.0
        self.last_cmd = None
        self.last_twist = Twist()

        self.sub = self.create_subscription(Twist, '/cmd_vel', self.on_twist, 10)
        self.timer = self.create_timer(0.05, self.on_timer)  # 20Hz

    def _open_serial(self, port, baud):
        try:
            self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.1)
            self.get_logger().info(f'Opened serial {port} @ {baud}')
        except Exception as e:
            self.get_logger().error(f'Open serial failed: {e}')
            self.ser = None

    def on_twist(self, msg: Twist):
        self.last_twist = msg
        self.last_twist_time = time.time()

    def decide(self, lin_x: float, ang_z: float) -> str:
        lin_db = float(self.get_parameter('lin_deadband').value)
        ang_db = float(self.get_parameter('ang_deadband').value)
        ang_pri = float(self.get_parameter('ang_turn_priority').value)
        inv_f = bool(self.get_parameter('invert_forward').value)
        inv_t = bool(self.get_parameter('invert_turn').value)

        # 死区
        if abs(lin_x) < lin_db:
            lin_x = 0.0
        if abs(ang_z) < ang_db:
            ang_z = 0.0

        # 静止 -> 停
        if lin_x == 0.0 and ang_z == 0.0:
            return 'S'

        # 原地转向优先
        if abs(ang_z) >= ang_pri and abs(lin_x) == 0.0:
            if ang_z > 0:
                return 'L' if not inv_t else 'R'
            else:
                return 'R' if not inv_t else 'L'

        # 仅直行/后退
        if abs(lin_x) > 0.0 and abs(ang_z) == 0.0:
            if lin_x > 0:
                return 'F' if not inv_f else 'B'
            else:
                return 'B' if not inv_f else 'F'

        # 同时给了线/角速度：简化策略
        if abs(ang_z) >= ang_pri:
            return 'L' if (ang_z > 0) ^ inv_t else 'R'
        else:
            return 'F' if (lin_x > 0) ^ inv_f else 'B'

    def send(self, cmd: str):
        if self.ser is None:
            # 尝试重连
            port = self.get_parameter('port').value
            baud = int(self.get_parameter('baudrate').value)
            self._open_serial(port, baud)
            if self.ser is None:
                return
        try:
            payload = (cmd + self.endline).encode('ascii')
            self.ser.write(payload)
            self.last_send_time = time.time()
            if self.print_tx:
                self.get_logger().info(f'TX: {cmd}')
        except Exception as e:
            self.get_logger().warn(f'serial write failed: {e}')
            try:
                if self.ser:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None

    def on_timer(self):
        now = time.time()
        timeout = float(self.get_parameter('cmd_timeout').value)
        keepalive_hz = float(self.get_parameter('keepalive_hz').value)
        keepalive_dt = (1.0 / keepalive_hz) if keepalive_hz > 0 else None

        # 超时：发 S
        if now - self.last_twist_time > timeout:
            if self.last_cmd != 'S':
                self.send('S')
                self.last_cmd = 'S'
            if keepalive_dt and (now - self.last_send_time) > keepalive_dt:
                self.send('S')
            return

        lin_x = getattr(self.last_twist.linear, 'x', 0.0)
        ang_z = getattr(self.last_twist.angular, 'z', 0.0)
        cmd = self.decide(lin_x, ang_z)

        if cmd != self.last_cmd:
            self.send(cmd)
            self.last_cmd = cmd
        else:
            if keepalive_dt and (now - self.last_send_time) > keepalive_dt:
                self.send(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = CmdBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        try:
            if node.ser:
                node.ser.close()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()