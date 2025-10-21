import re
import threading
import time
import math
import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist

G = 9.80665
DEG2RAD = 3.141592653589793 / 180.0

# !! 新的数据格式正则表达式（yaw 替代 pitch）
LINE_RE = re.compile(
    r"ax:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"ay:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"az:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"gx:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"gy:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"gz:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"yaw:\s*([+-]?\d+(?:\.\d+)?)"              # !! pitch → yaw
)

class IMUYawSerialNode(Node):
    def __init__(self):
        super().__init__('imu_yaw_serial_node')
        
        # ==================== 串口参数 ====================
        self.declare_parameter('port', '/dev/rfcomm0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('timeout_ms', 200)
        self.declare_parameter('frame_id', 'imu_link')
        
        # ==================== IMU 参数 ====================
        self.declare_parameter('gyro_in_deg', True)
        self.declare_parameter('accel_in_g', True)
        self.declare_parameter('yaw_in_deg', True)          # !! yaw 是否为角度
        self.declare_parameter('gyro_scale', 1.0)
        self.declare_parameter('accel_scale', 1.0)
        self.declare_parameter('yaw_scale', 1.0)            # !! yaw 缩放因子
        self.declare_parameter('gz_deadband', 0.02)         # !! gz 死区（rad/s）
        self.declare_parameter('gz_lpf_alpha', 0.9)         # !! gz 低通滤波系数
        
        # !! 是否发布 yaw 姿态（四元数）
        self.declare_parameter('publish_yaw_orientation', True)  # 默认不发布（避免漂移）
        self.declare_parameter('yaw_covariance', 0.40)            # yaw 姿态协方差
        
        # ==================== 速度控制参数 ====================
        self.declare_parameter('use_pwm_control', True)
        self.declare_parameter('pwm_frequency', 20.0)
        self.declare_parameter('max_linear_vel', 0.20)
        self.declare_parameter('max_angular_vel', 0.80)
        self.declare_parameter('lin_deadband', 0.05)
        self.declare_parameter('ang_deadband', 0.10)
        self.declare_parameter('ang_turn_priority', 0.20)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('invert_forward', False)
        self.declare_parameter('invert_turn', False)
        self.declare_parameter('endline', '\n')
        self.declare_parameter('print_tx', False)

        # ==================== 打开串口 ====================
        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baudrate').get_parameter_value().integer_value
        timeout_ms = self.get_parameter('timeout_ms').get_parameter_value().integer_value

        try:
            self.ser = serial.Serial(port=port, baudrate=baud, timeout=timeout_ms/1000.0)
            self.get_logger().info(f'IMU 串口已打开: {port} @ {baud} baud')
        except Exception as e:
            self.get_logger().fatal(f'打开串口失败: {e}')
            raise
        
        self.ser_lock = threading.Lock()

        # ==================== IMU 发布器 ====================
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=50
        )
        self.pub = self.create_publisher(Imu, '/imu/raw', qos)

        # ==================== IMU 读取线程 ====================
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()

        self.gz_prev = 0.0
        
        # ==================== cmd_vel 订阅 ====================
        self.last_twist = Twist()
        self.last_twist_time = 0.0
        self.pwm_phase = 0.0
        
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.on_twist, 10)
        
        # ==================== PWM 定时器 ====================
        pwm_freq = float(self.get_parameter('pwm_frequency').value)
        self.timer = self.create_timer(1.0 / pwm_freq, self.on_timer)

    def destroy_node(self):
        """清理资源"""
        self._stop.set()
        try:
            if self.ser and self.ser.is_open:
                self.ser.write(('S' + self.get_parameter('endline').value).encode('ascii'))
                time.sleep(0.1)
                self.ser.close()
                self.get_logger().info('串口已关闭')
        except Exception:
            pass
        super().destroy_node()

    # ==================== IMU 数据读取线程 ====================
    def read_loop(self):
        """
        IMU 数据读取线程
        
        新格式：ax:-0.16, ay:0.01, az:1.01, gx:0.08, gy:0.06, gz:0.00, yaw:-0.22
        """
        frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        gyro_in_deg = self.get_parameter('gyro_in_deg').get_parameter_value().bool_value
        accel_in_g = self.get_parameter('accel_in_g').get_parameter_value().bool_value
        yaw_in_deg = self.get_parameter('yaw_in_deg').get_parameter_value().bool_value
        gyro_scale = float(self.get_parameter('gyro_scale').get_parameter_value().double_value)
        accel_scale = float(self.get_parameter('accel_scale').get_parameter_value().double_value)
        yaw_scale = float(self.get_parameter('yaw_scale').get_parameter_value().double_value)
        gz_deadband = float(self.get_parameter('gz_deadband').get_parameter_value().double_value)
        gz_lpf_alpha = float(self.get_parameter('gz_lpf_alpha').get_parameter_value().double_value)
        publish_yaw = bool(self.get_parameter('publish_yaw_orientation').get_parameter_value().bool_value)
        yaw_cov = float(self.get_parameter('yaw_covariance').get_parameter_value().double_value)
        
        ang_cov = 0.02
        acc_cov = 0.001

        while not self._stop.is_set():
            try:
                # 读取一行数据
                with self.ser_lock:
                    line = self.ser.readline().decode('ascii', errors='ignore').strip()
                
                if not line:
                    continue
                
                # 解析数据
                m = LINE_RE.match(line)
                if not m:
                    # self.get_logger().warn(f'数据格式不匹配: {line}')
                    continue
                
                # !! 提取 7 个值：ax, ay, az, gx, gy, gz, yaw
                ax, ay, az, gx, gy, gz, yaw = [float(v) for v in m.groups()]

                # ==================== 单位转换：加速度 ====================
                if accel_in_g:
                    ax *= G
                    ay *= G
                    az *= G
                ax *= accel_scale
                ay *= accel_scale
                az *= accel_scale

                # ==================== 单位转换：角速度 ====================
                if gyro_in_deg:
                    gx *= DEG2RAD
                    gy *= DEG2RAD
                    gz *= DEG2RAD
                gx *= gyro_scale
                gy *= gyro_scale
                gz *= gyro_scale

                # !! 单位转换：yaw 角度
                if yaw_in_deg:
                    yaw *= DEG2RAD
                yaw *= yaw_scale

                # ==================== 死区处理：gz ====================
                if abs(gz) < gz_deadband:
                    gz = 0.0
                
                # ==================== 低通滤波：gz ====================
                gz_filt = gz_lpf_alpha * self.gz_prev + (1.0 - gz_lpf_alpha) * gz
                self.gz_prev = gz_filt

                # ==================== 构造 IMU 消息 ====================
                msg = Imu()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = frame_id
                
                # !! 方向信息（可选）
                if publish_yaw:
                    # 使用 yaw 构造四元数（绕 z 轴旋转）
                    half_yaw = yaw / 2.0
                    msg.orientation.x = 0.0
                    msg.orientation.y = 0.0
                    msg.orientation.z = math.sin(half_yaw)
                    msg.orientation.w = math.cos(half_yaw)
                    
                    # 设置协方差
                    msg.orientation_covariance[0] = 1e6   # roll 不可信
                    msg.orientation_covariance[4] = 1e6   # pitch 不可信
                    msg.orientation_covariance[8] = yaw_cov  # yaw 协方差
                else:
                    # 不发布姿态（推荐，避免漂移）
                    msg.orientation_covariance[0] = -1.0

                # !! 角速度（关键：gz 用于 EKF 融合）
                msg.angular_velocity.x = 0.0      # !! 只使用 gz
                msg.angular_velocity.y = 0.0      # !! 只使用 gz
                msg.angular_velocity.z = gz_filt  # !! 滤波后的 gz
                msg.angular_velocity_covariance[0] = 1e6    # gx 不可信
                msg.angular_velocity_covariance[4] = 1e6    # gy 不可信
                msg.angular_velocity_covariance[8] = ang_cov  # gz 协方差

                # 线加速度（不使用，但仍发布）
                msg.linear_acceleration.x = ax
                msg.linear_acceleration.y = ay
                msg.linear_acceleration.z = az
                msg.linear_acceleration_covariance[0] = acc_cov
                msg.linear_acceleration_covariance[4] = acc_cov
                msg.linear_acceleration_covariance[8] = acc_cov

                # 发布 IMU 数据
                self.pub.publish(msg)
                
            except Exception as e:
                self.get_logger().warn(f'IMU 读取/解析异常: {e}')

    # ==================== cmd_vel 处理（与原版相同）====================
    def on_twist(self, msg: Twist):
        """接收 /cmd_vel 消息"""
        self.last_twist.linear.x = msg.linear.x
        self.last_twist.linear.y = 0.0
        self.last_twist.angular.z = msg.angular.z
        self.last_twist_time = time.time()

    def on_timer(self):
        """PWM 定时器"""
        now = time.time()
        timeout = float(self.get_parameter('cmd_timeout').value)
        
        if now - self.last_twist_time > timeout:
            self.send_raw_cmd('S')
            self.pwm_phase = 0.0
            return
        
        use_pwm = bool(self.get_parameter('use_pwm_control').value)
        lin_x = self.last_twist.linear.x
        ang_z = self.last_twist.angular.z
        
        if not use_pwm:
            cmd = self.decide_cmd_simple(lin_x, ang_z)
            self.send_raw_cmd(cmd)
        else:
            cmd = self.decide_cmd_pwm(lin_x, ang_z)
            self.send_raw_cmd(cmd)

    def decide_cmd_simple(self, lin_x: float, ang_z: float) -> str:
        """简单映射"""
        lin_db = float(self.get_parameter('lin_deadband').value)
        ang_db = float(self.get_parameter('ang_deadband').value)
        ang_pri = float(self.get_parameter('ang_turn_priority').value)
        inv_f = bool(self.get_parameter('invert_forward').value)
        inv_t = bool(self.get_parameter('invert_turn').value)
        
        if abs(lin_x) < lin_db: lin_x = 0.0
        if abs(ang_z) < ang_db: ang_z = 0.0
            
        if lin_x == 0.0 and ang_z == 0.0:
            return 'S'
            
        if abs(ang_z) >= ang_pri:
            return ('L' if ang_z > 0 else 'R') if not inv_t else ('R' if ang_z > 0 else 'L')
            
        if abs(lin_x) > 0.0:
            return ('F' if lin_x > 0 else 'B') if not inv_f else ('B' if lin_x > 0 else 'F')
            
        return 'S'

    def decide_cmd_pwm(self, lin_x: float, ang_z: float) -> str:
        """PWM 模拟速度控制"""
        lin_db = float(self.get_parameter('lin_deadband').value)
        ang_db = float(self.get_parameter('ang_deadband').value)
        ang_pri = float(self.get_parameter('ang_turn_priority').value)
        max_lin = float(self.get_parameter('max_linear_vel').value)
        inv_f = bool(self.get_parameter('invert_forward').value)
        inv_t = bool(self.get_parameter('invert_turn').value)
        
        if abs(lin_x) < lin_db: lin_x = 0.0
        if abs(ang_z) < ang_db: ang_z = 0.0
        
        if lin_x == 0.0 and ang_z == 0.0:
            self.pwm_phase = 0.0
            return 'S'
        
        if lin_x == 0.0 and abs(ang_z) > 0.0:
            self.pwm_phase = 0.0
            cmd = ('L' if ang_z > 0 else 'R') if not inv_t else ('R' if ang_z > 0 else 'L')
            return cmd
        
        if abs(ang_z) >= ang_pri:
            self.pwm_phase = 0.0
            cmd = ('L' if ang_z > 0 else 'R') if not inv_t else ('R' if ang_z > 0 else 'L')
            return cmd
        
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
        """发送指令"""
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
    node = IMUYawSerialNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()