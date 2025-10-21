import re
import threading
import time
import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist

G = 9.80665
DEG2RAD = 3.141592653589793 / 180.0

LINE_RE = re.compile(
    r"ax:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"ay:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"az:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"gx:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"gy:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"gz:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"pitch:\s*([+-]?\d+(?:\.\d+)?)"
)

class IMUSerialNode(Node):
    def __init__(self):
        super().__init__('imu_serial_node')
        # 可配置参数
        self.declare_parameter('port', '/dev/rfcomm0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('gyro_in_deg', True)
        self.declare_parameter('accel_in_g', True)
        self.declare_parameter('gyro_scale', 1.0)
        self.declare_parameter('accel_scale', 1.0)
        self.declare_parameter('timeout_ms', 200)
        self.declare_parameter('yaw_deadband', 0.02)
        self.declare_parameter('yaw_lpf_alpha', 0.9)
        
        # !! 离散速度控制参数（PWM 模拟）
        self.declare_parameter('use_pwm_control', True)       # 是否使用 PWM 模拟速度
        self.declare_parameter('pwm_frequency', 20.0)         # PWM 频率（Hz）
        self.declare_parameter('max_linear_vel', 0.20)        # 小车最大线速度（m/s）
        self.declare_parameter('max_angular_vel', 0.80)       # 小车最大角速度（rad/s）
        self.declare_parameter('lin_deadband', 0.05)          # 线速度死区
        self.declare_parameter('ang_deadband', 0.10)          # 角速度死区
        self.declare_parameter('ang_turn_priority', 0.20)     # 原地转向阈值
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('invert_forward', False)
        self.declare_parameter('invert_turn', False)
        self.declare_parameter('endline', '\n')
        self.declare_parameter('print_tx', False)             # !! 关闭过多日志

        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baudrate').get_parameter_value().integer_value
        timeout_ms = self.get_parameter('timeout_ms').get_parameter_value().integer_value

        try:
            self.ser = serial.Serial(port=port, baudrate=baud, timeout=timeout_ms/1000.0)
        except Exception as e:
            self.get_logger().fatal(f'打开串口失败: {e}')
            raise
        self.ser_lock = threading.Lock()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=50
        )
        self.pub = self.create_publisher(Imu, '/imu/raw', qos)
        self.get_logger().info(f'IMU 串口已打开: {port} @ {baud} baud')

        self._stop = threading.Event()
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()

        self.gz_prev = 0.0
        
        # !! cmd_vel 桥接状态
        self.last_twist = Twist()
        self.last_twist_time = 0.0
        self.pwm_phase = 0.0  # PWM 相位累积器（仅用于线速度）
        
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.on_twist, 10)
        
        # !! 使用高频定时器（PWM 频率）
        pwm_freq = float(self.get_parameter('pwm_frequency').value)
        self.timer = self.create_timer(1.0 / pwm_freq, self.on_timer)

    def destroy_node(self):
        self._stop.set()
        try:
            if self.ser and self.ser.is_open:
                self.ser.write(('S' + self.get_parameter('endline').value).encode('ascii'))
                time.sleep(0.1)
                self.ser.close()
        except Exception:
            pass
        super().destroy_node()

    # ===================== /cmd_vel → 串口发送（PWM 模拟）=====================
    def on_twist(self, msg: Twist):
        """接收 /cmd_vel，忽略 y 方向速度"""
        self.last_twist.linear.x = msg.linear.x
        self.last_twist.linear.y = 0.0  # !! 强制忽略 y
        self.last_twist.angular.z = msg.angular.z
        self.last_twist_time = time.time()

    def on_timer(self):
        """PWM 定时器：根据速度大小决定开/关比例"""
        now = time.time()
        timeout = float(self.get_parameter('cmd_timeout').value)
        
        # 超时刹停
        if now - self.last_twist_time > timeout:
            self.send_raw_cmd('S')
            return
        
        use_pwm = bool(self.get_parameter('use_pwm_control').value)
        lin_x = self.last_twist.linear.x
        ang_z = self.last_twist.angular.z
        
        if not use_pwm:
            # !! 原始逻辑：直接映射（不推荐）
            cmd = self.decide_cmd_simple(lin_x, ang_z)
            self.send_raw_cmd(cmd)
        else:
            # !! PWM 模拟速度（仅前进/后退）
            cmd = self.decide_cmd_pwm(lin_x, ang_z)
            self.send_raw_cmd(cmd)

    def decide_cmd_simple(self, lin_x: float, ang_z: float) -> str:
        """简单映射（原有逻辑）"""
        lin_db = float(self.get_parameter('lin_deadband').value)
        ang_db = float(self.get_parameter('ang_deadband').value)
        ang_pri = float(self.get_parameter('ang_turn_priority').value)
        inv_f = bool(self.get_parameter('invert_forward').value)
        inv_t = bool(self.get_parameter('invert_turn').value)
        
        if abs(lin_x) < lin_db: lin_x = 0.0
        if abs(ang_z) < ang_db: ang_z = 0.0
            
        if lin_x == 0.0 and ang_z == 0.0:
            return 'S'
            
        # 优先原地转向
        if abs(ang_z) >= ang_pri:
            return ('L' if ang_z > 0 else 'R') if not inv_t else ('R' if ang_z > 0 else 'L')
            
        # 直行
        if abs(lin_x) > 0.0:
            return ('F' if lin_x > 0 else 'B') if not inv_f else ('B' if lin_x > 0 else 'F')
            
        return 'S'

    def decide_cmd_pwm(self, lin_x: float, ang_z: float) -> str:
        """PWM 模拟速度控制（支持纯转向 + 纯前进）"""
        lin_db = float(self.get_parameter('lin_deadband').value)
        ang_db = float(self.get_parameter('ang_deadband').value)
        ang_pri = float(self.get_parameter('ang_turn_priority').value)
        max_lin = float(self.get_parameter('max_linear_vel').value)
        inv_f = bool(self.get_parameter('invert_forward').value)
        inv_t = bool(self.get_parameter('invert_turn').value)
        
        # 死区
        if abs(lin_x) < lin_db: lin_x = 0.0
        if abs(ang_z) < ang_db: ang_z = 0.0
        
        # !! 情况 1：静止
        if lin_x == 0.0 and ang_z == 0.0:
            self.pwm_phase = 0.0
            return 'S'
        
        # !! 情况 2：纯转向（线速度为 0，角速度 > 0）
        # !! 关键修复：这里会捕获 angular.z=0.07 的情况
        if lin_x == 0.0 and abs(ang_z) > 0.0:
            self.pwm_phase = 0.0
            cmd = ('L' if ang_z > 0 else 'R') if not inv_t else ('R' if ang_z > 0 else 'L')
            return cmd
        
        # !! 情况 3：强制原地转向（角速度 >= 阈值，即使有线速度）
        if abs(ang_z) >= ang_pri:
            self.pwm_phase = 0.0
            cmd = ('L' if ang_z > 0 else 'R') if not inv_t else ('R' if ang_z > 0 else 'L')
            return cmd
        
        # !! 情况 4：纯前进/后退（角速度在死区或很小）
        if abs(lin_x) > 0.0:
            lin_duty = abs(lin_x) / max_lin if max_lin > 0 else 0.0
            lin_duty = max(0.0, min(1.0, lin_duty))
            
            self.pwm_phase += lin_duty
            if self.pwm_phase >= 1.0:
                self.pwm_phase -= 1.0
                cmd = ('F' if lin_x > 0 else 'B') if not inv_f else ('B' if lin_x > 0 else 'F')
                return cmd
            else:
                return 'S'
        
        return 'S'

    def send_raw_cmd(self, cmd: str):
        """直接发送指令（无去抖）"""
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

    # ============================================================

    def read_loop(self):
        frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        gyro_in_deg = self.get_parameter('gyro_in_deg').get_parameter_value().bool_value
        accel_in_g = self.get_parameter('accel_in_g').get_parameter_value().bool_value
        gyro_scale = float(self.get_parameter('gyro_scale').get_parameter_value().double_value)
        accel_scale = float(self.get_parameter('accel_scale').get_parameter_value().double_value)
        yaw_deadband = float(self.get_parameter('yaw_deadband').get_parameter_value().double_value)
        yaw_lpf_alpha = float(self.get_parameter('yaw_lpf_alpha').get_parameter_value().double_value)
        
        ang_cov = 0.02
        acc_cov = 0.001

        while not self._stop.is_set():
            try:
                with self.ser_lock:
                    line = self.ser.readline().decode('ascii', errors='ignore').strip()
                if not line:
                    continue
                m = LINE_RE.match(line)
                if not m:
                    continue
                ax, ay, az, gx, gy, gz, pitch = [float(v) for v in m.groups()]

                if accel_in_g:
                    ax *= G; ay *= G; az *= G
                ax *= accel_scale; ay *= accel_scale; az *= accel_scale

                if gyro_in_deg:
                    gx *= DEG2RAD; gy *= DEG2RAD; gz *= DEG2RAD
                gx *= gyro_scale; gy *= gyro_scale; gz *= gyro_scale

                if abs(gz) < yaw_deadband:
                    gz = 0.0
                gz_filt = yaw_lpf_alpha * self.gz_prev + (1.0 - yaw_lpf_alpha) * gz
                self.gz_prev = gz_filt

                msg = Imu()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = frame_id
                msg.orientation_covariance[0] = -1.0

                msg.angular_velocity.x = 0.0
                msg.angular_velocity.y = 0.0
                msg.angular_velocity.z = gz_filt
                msg.angular_velocity_covariance[0] = 1e6
                msg.angular_velocity_covariance[4] = 1e6
                msg.angular_velocity_covariance[8] = ang_cov

                msg.linear_acceleration.x = ax
                msg.linear_acceleration.y = ay
                msg.linear_acceleration.z = az
                msg.linear_acceleration_covariance[0] = acc_cov
                msg.linear_acceleration_covariance[4] = acc_cov
                msg.linear_acceleration_covariance[8] = acc_cov

                self.pub.publish(msg)
            except Exception as e:
                self.get_logger().warn(f'读取/解析异常: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = IMUSerialNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()