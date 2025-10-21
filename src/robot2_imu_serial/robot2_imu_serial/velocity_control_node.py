import re
import threading
import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# 常量定义
G = 9.80665
DEG2RAD = 3.141592653589793 / 180.0

# IMU 数据正则表达式
LINE_RE = re.compile(
    r"ax:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"ay:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"az:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"gx:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"gy:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"gz:\s*([+-]?\d+(?:\.\d+)?),\s*"
    r"pitch:\s*([+-]?\d+(?:\.\d+)?)"
)

class VelocityControlNode(Node):
    def __init__(self):
        super().__init__('velocity_control_node')
        
        # ==================== 串口参数 ====================
        self.declare_parameter('port', '/dev/rfcomm0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('timeout_ms', 200)
        self.declare_parameter('endline', '')
        self.declare_parameter('print_tx', True)
        
        # ==================== IMU 参数 ====================
        self.declare_parameter('enable_imu', False)            # 是否启用 IMU 读取
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('gyro_in_deg', True)
        self.declare_parameter('accel_in_g', True)
        self.declare_parameter('gyro_scale', 1.0)
        self.declare_parameter('accel_scale', 1.0)
        self.declare_parameter('yaw_deadband', 0.02)
        self.declare_parameter('yaw_lpf_alpha', 0.9)
        
        # ==================== 速度控制参数 ====================
        # 下位机速度范围参数（浮点数）
        self.declare_parameter('device_min_linear_vel', 0.15)
        self.declare_parameter('device_max_linear_vel', 0.4)
        self.declare_parameter('device_min_angular_vel', 0.7)
        self.declare_parameter('device_max_angular_vel', 0.9)
        
        # ROS 速度范围参数
        self.declare_parameter('ros_max_linear_vel', 0.40)
        self.declare_parameter('ros_max_angular_vel', 1.0)
        
        # 死区和超时
        self.declare_parameter('lin_deadband', 0.01)
        self.declare_parameter('ang_deadband', 0.10)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('send_frequency', 10.0)
        
        # 运动优先级参数
        self.declare_parameter('angular_priority_threshold', 0.20)
        
        # 浮点数精度
        self.declare_parameter('float_precision', 4)

        # ==================== 状态稳定和去抖 ====================
        self.last_cmd_x = 0.0
        self.last_cmd_yaw = 0.0
        self.consecutive_same_cmd = 0
        self.declare_parameter('cmd_change_threshold', 0.05)
        self.declare_parameter('min_consecutive_count', 2)
        
        # 速度衰减（避免转过头）
        self.declare_parameter('enable_velocity_decay', True)
        self.declare_parameter('decay_factor', 0.85)
        
        # ==================== 打开串口 ====================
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

        # ==================== IMU 发布器 ====================
        if bool(self.get_parameter('enable_imu').value):
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=50
            )
            self.imu_pub = self.create_publisher(Imu, '/imu/raw', qos)
            self.gz_prev = 0.0
            self.get_logger().info('IMU 数据发布已启用: /imu/raw')
            
            # 启动 IMU 读取线程
            self._stop = threading.Event()
            self.imu_thread = threading.Thread(target=self.imu_read_loop, daemon=True)
            self.imu_thread.start()
        else:
            self.imu_pub = None
            self._stop = None
            self.get_logger().info('IMU 数据读取已禁用')

        # ==================== cmd_vel 订阅 ====================
        self.last_twist = Twist()
        self.last_twist_time = 0.0
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.on_twist, 10)
        
        # 定时发送速度指令
        send_freq = float(self.get_parameter('send_frequency').value)
        self.timer = self.create_timer(1.0 / send_freq, self.on_timer)

    def destroy_node(self):
        """清理资源"""
        # 停止 IMU 线程
        if self._stop is not None:
            self._stop.set()
        
        # 停车并关闭串口
        try:
            if self.ser and self.ser.is_open:
                self.send_velocity_cmd(0.0, 0.0)
                time.sleep(0.1)
                self.ser.close()
                self.get_logger().info('串口已关闭')
        except Exception:
            pass
        super().destroy_node()

    # ==================== IMU 数据读取线程 ====================
    def imu_read_loop(self):
        """
        IMU 数据读取线程
        
        功能：
        - 从串口读取 IMU 数据行
        - 解析并发布到 /imu/raw 话题
        - 低通滤波处理角速度
        """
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
                # 读取一行数据
                with self.ser_lock:
                    line = self.ser.readline().decode('ascii', errors='ignore').strip()
                
                if not line:
                    continue
                
                # 解析 IMU 数据
                m = LINE_RE.match(line)
                if not m:
                    continue
                
                ax, ay, az, gx, gy, gz, pitch = [float(v) for v in m.groups()]

                # 单位转换：加速度
                if accel_in_g:
                    ax *= G
                    ay *= G
                    az *= G
                ax *= accel_scale
                ay *= accel_scale
                az *= accel_scale

                # 单位转换：角速度
                if gyro_in_deg:
                    gx *= DEG2RAD
                    gy *= DEG2RAD
                    gz *= DEG2RAD
                gx *= gyro_scale
                gy *= gyro_scale
                gz *= gyro_scale

                # 死区处理：yaw 角速度
                if abs(gz) < yaw_deadband:
                    gz = 0.0
                
                # 低通滤波
                gz_filt = yaw_lpf_alpha * self.gz_prev + (1.0 - yaw_lpf_alpha) * gz
                self.gz_prev = gz_filt

                # 构造 IMU 消息
                msg = Imu()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = frame_id
                msg.orientation_covariance[0] = -1.0  # 无方向数据

                # 角速度
                msg.angular_velocity.x = 0.0
                msg.angular_velocity.y = 0.0
                msg.angular_velocity.z = gz_filt
                msg.angular_velocity_covariance[0] = 1e6
                msg.angular_velocity_covariance[4] = 1e6
                msg.angular_velocity_covariance[8] = ang_cov

                # 线加速度
                msg.linear_acceleration.x = ax
                msg.linear_acceleration.y = ay
                msg.linear_acceleration.z = az
                msg.linear_acceleration_covariance[0] = acc_cov
                msg.linear_acceleration_covariance[4] = acc_cov
                msg.linear_acceleration_covariance[8] = acc_cov

                # 发布 IMU 数据
                if self.imu_pub:
                    self.imu_pub.publish(msg)
                    
            except Exception as e:
                self.get_logger().warn(f'IMU 读取/解析异常: {e}')

    # ==================== cmd_vel 处理 ====================
    def on_twist(self, msg: Twist):
        """接收 /cmd_vel 消息"""
        self.last_twist.linear.x = msg.linear.x
        self.last_twist.angular.z = msg.angular.z
        self.last_twist_time = time.time()

    def on_timer(self):
        """定时器：发送速度指令（带去抖和衰减）"""
        now = time.time()
        timeout = float(self.get_parameter('cmd_timeout').value)
        
        # 超时检查：停车
        if now - self.last_twist_time > timeout:
            self.send_velocity_cmd(0.0, 0.0)
            self.last_cmd_x = 0.0
            self.last_cmd_yaw = 0.0
            self.consecutive_same_cmd = 0
            return
        
        # 获取当前速度
        lin_x = self.last_twist.linear.x
        ang_z = self.last_twist.angular.z
        
        # 死区处理
        lin_db = float(self.get_parameter('lin_deadband').value)
        ang_db = float(self.get_parameter('ang_deadband').value)
        
        if abs(lin_x) < lin_db:
            lin_x = 0.0
        if abs(ang_z) < ang_db:
            ang_z = 0.0
        
        # 互斥决策
        x_cmd, yaw_cmd = self.decide_exclusive_motion(lin_x, ang_z)
        
        # 速度衰减（避免转过头）
        if bool(self.get_parameter('enable_velocity_decay').value):
            x_cmd, yaw_cmd = self.apply_velocity_decay(x_cmd, yaw_cmd)
        
        # 去抖处理
        x_cmd, yaw_cmd = self.debounce_command(x_cmd, yaw_cmd)
        
        # 发送指令
        self.send_velocity_cmd(x_cmd, yaw_cmd)

    def decide_exclusive_motion(self, lin_vel: float, ang_vel: float) -> tuple:
        """
        互斥运动决策：x 和 yaw 只能有一个不为 0
        
        优先级规则：
        1. 如果线速度和角速度都为 0 → 停车 (0, 0)
        2. 如果角速度 >= 阈值 → 优先旋转 (0, yaw)
        3. 如果线速度 != 0 且角速度 < 阈值 → 优先直行 (x, 0)
        4. 如果只有角速度 != 0 → 旋转 (0, yaw)
        5. 如果只有线速度 != 0 → 直行 (x, 0)
        
        Args:
            lin_vel: ROS 线速度（m/s）
            ang_vel: ROS 角速度（rad/s）
            
        Returns:
            (x_cmd, yaw_cmd): 下位机速度指令（保证只有一个不为 0）
        """
        ang_priority_threshold = float(self.get_parameter('angular_priority_threshold').value)
        
        # 情况 1：都为 0（停车）
        if lin_vel == 0.0 and ang_vel == 0.0:
            return 0.0, 0.0
        
        # 情况 2：角速度 >= 阈值（优先旋转）
        if abs(ang_vel) >= ang_priority_threshold:
            # 只旋转，不前进
            _, yaw_cmd = self.ros_to_device_velocity(0.0, ang_vel)
            return 0.0, yaw_cmd
        
        # 情况 3：线速度不为 0，角速度 < 阈值（优先直行）
        if lin_vel != 0.0:
            # 只前进，不旋转
            x_cmd, _ = self.ros_to_device_velocity(lin_vel, 0.0)
            return x_cmd, 0.0
        
        # 情况 4：只有角速度（小于阈值，但线速度为 0）
        if ang_vel != 0.0:
            # 只旋转
            _, yaw_cmd = self.ros_to_device_velocity(0.0, ang_vel)
            return 0.0, yaw_cmd
        
        # 默认：停车
        return 0.0, 0.0

    def ros_to_device_velocity(self, lin_vel: float, ang_vel: float) -> tuple:
        """
        将 ROS 速度（m/s, rad/s）转换为下位机浮点数值
        
        映射规则：
        - lin_vel: [-ros_max_linear, ros_max_linear] → [device_min_linear, device_max_linear]
        - ang_vel: [-ros_max_angular, ros_max_angular] → [device_min_angular, device_max_angular]
        - 当 ROS 速度为 0 时，下位机速度也为 0
        
        Args:
            lin_vel: 线速度（m/s）
            ang_vel: 角速度（rad/s）
            
        Returns:
            (x_cmd, yaw_cmd): 下位机浮点数值
        """
        ros_max_lin = float(self.get_parameter('ros_max_linear_vel').value)
        ros_max_ang = float(self.get_parameter('ros_max_angular_vel').value)
        
        dev_min_lin = float(self.get_parameter('device_min_linear_vel').value)
        dev_max_lin = float(self.get_parameter('device_max_linear_vel').value)
        dev_min_ang = float(self.get_parameter('device_min_angular_vel').value)
        dev_max_ang = float(self.get_parameter('device_max_angular_vel').value)
        
        precision = int(self.get_parameter('float_precision').value)
        
        # 限幅 ROS 速度
        lin_vel = max(-ros_max_lin, min(ros_max_lin, lin_vel))
        ang_vel = max(-ros_max_ang, min(ros_max_ang, ang_vel))
        
        # 线速度映射
        if abs(lin_vel) < 1e-6:
            x_cmd = 0.0
        else:
            lin_ratio = lin_vel / ros_max_lin
            if lin_ratio > 0:
                x_cmd = dev_min_lin + (dev_max_lin - dev_min_lin) * lin_ratio
            else:
                x_cmd = -dev_min_lin + (dev_max_lin - dev_min_lin) * lin_ratio
        
        # 角速度映射
        if abs(ang_vel) < 1e-6:
            yaw_cmd = 0.0
        else:
            ang_ratio = ang_vel / ros_max_ang
            if ang_ratio > 0:
                yaw_cmd = dev_min_ang + (dev_max_ang - dev_min_ang) * ang_ratio
            else:
                yaw_cmd = -dev_min_ang + (dev_max_ang - dev_min_ang) * ang_ratio
        
        # 四舍五入到指定精度
        x_cmd = round(x_cmd, precision)
        yaw_cmd = round(yaw_cmd, precision)
        
        return x_cmd, yaw_cmd

    def apply_velocity_decay(self, x_cmd: float, yaw_cmd: float) -> tuple:
        """
        速度衰减：如果指令与上次相同，逐渐降低速度（避免转过头）
        """
        decay_factor = float(self.get_parameter('decay_factor').value)
        threshold = float(self.get_parameter('cmd_change_threshold').value)
        
        # 检查指令是否与上次相同
        x_same = abs(x_cmd - self.last_cmd_x) < threshold
        yaw_same = abs(yaw_cmd - self.last_cmd_yaw) < threshold
        
        if x_same and yaw_same and self.consecutive_same_cmd > 0:
            # 相同指令，应用衰减
            if abs(x_cmd) > 1e-6:
                x_cmd *= decay_factor
            if abs(yaw_cmd) > 1e-6:
                yaw_cmd *= decay_factor
            
            self.consecutive_same_cmd += 1
        else:
            # 新指令，重置计数
            self.consecutive_same_cmd = 0
        
        return x_cmd, yaw_cmd

    def debounce_command(self, x_cmd: float, yaw_cmd: float) -> tuple:
        """
        去抖处理：只有连续 N 次相同指令才执行
        """
        threshold = float(self.get_parameter('cmd_change_threshold').value)
        min_count = int(self.get_parameter('min_consecutive_count').value)
        
        # 检查指令是否与上次相同
        x_same = abs(x_cmd - self.last_cmd_x) < threshold
        yaw_same = abs(yaw_cmd - self.last_cmd_yaw) < threshold
        
        if x_same and yaw_same:
            self.consecutive_same_cmd += 1
        else:
            self.consecutive_same_cmd = 1
            self.last_cmd_x = x_cmd
            self.last_cmd_yaw = yaw_cmd
        
        # 只有达到最小连续次数才输出新指令
        if self.consecutive_same_cmd >= min_count:
            return x_cmd, yaw_cmd
        else:
            # 保持上次指令
            return self.last_cmd_x, self.last_cmd_yaw

    def send_velocity_cmd(self, x: float, yaw: float):
        """
        发送速度指令到下位机
        
        格式：x:%.4f,yaw:%.4f
        """
        endline = self.get_parameter('endline').value
        print_tx = bool(self.get_parameter('print_tx').value)
        precision = int(self.get_parameter('float_precision').value)
        
        # 构造指令字符串
        cmd_str = f"x:{x:.{precision}f},yaw:{yaw:.{precision}f}"
        
        try:
            with self.ser_lock:
                if self.ser and self.ser.is_open:
                    self.ser.write((cmd_str + endline).encode('ascii'))
                    if print_tx:
                        self.get_logger().info(f'TX: {cmd_str}')
        except Exception as e:
            self.get_logger().warn(f'串口发送失败: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = VelocityControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()