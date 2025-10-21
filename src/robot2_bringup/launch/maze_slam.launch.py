import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    
    # 配置文件路径
    bringup_dir = get_package_share_directory('robot2_bringup')
    ekf_config = os.path.join(bringup_dir, 'config', 'ekf.yaml')
    slam_config = os.path.join(bringup_dir, 'config', 'slam_toolbox.yaml')
    
    # Launch 参数
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # ===================================================================
    # 机器人的基础TF和传感器驱动 (从 slamtoolbox_nav2.launch.py 添加)
    # ===================================================================
    static_tf_laser = Node(
        package='tf2_ros', 
        executable='static_transform_publisher',
        arguments=['-0.05','0','0.10','3.141592653589793','0','0','base_link','laser_frame'], 
        output='screen'
    )
    
    static_tf_imu = Node(
        package='tf2_ros', 
        executable='static_transform_publisher',
        arguments=['0.13','0','0','3.141592653589793','0','0','base_link','imu_link'], 
        output='screen'
    )

    imu_serial = Node(
        package='robot2_imu_serial', 
        executable='imu_serial_node', 
        output='screen',
        parameters=[{
            'port': '/dev/rfcomm0',
            'baudrate': 115200,
            'frame_id': 'imu_link',
            'gyro_in_deg': True,
            'accel_in_g': True,
            'yaw_deadband': 0.02,
            'yaw_lpf_alpha': 0.9,
            
            # !! PWM 控制参数（关键修改）
            'use_pwm_control': False,
            'pwm_frequency': 30.0,              # !! 20.0 → 30.0（提高频率）
            'max_linear_vel': 0.20,
            'max_angular_vel': 0.80,
            
            # !! 死区和阈值
            'lin_deadband': 0.01,               # !! 降低死区（更敏感）
            'ang_deadband': 0.02,
            'ang_turn_priority': 0.25,
            'cmd_timeout': 0.5,
            'invert_forward': False,
            'invert_turn': False,
            'endline': '\n',
            'print_tx': False                    # !! 开启日志（调试用）
        }]
    )
    
    return LaunchDescription([
        
        # 参数声明
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),
        
        # 0. 静态TF变换 (机器人几何结构)
        static_tf_laser,
        static_tf_imu,
        
        # 1. IMU驱动节点
        imu_serial,
        
        # 2. RF2O 激光里程计 (修改后的版本)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                get_package_share_directory('rf2o_laser_odometry'),
                '/launch/rf2o_laser_odometry.launch.py'
            ])
        ),
        
        # 3. Robot Localization EKF - 融合 RF2O 和 IMU
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config, {'use_sim_time': use_sim_time}],
            remappings=[
                ('/odometry/filtered', '/odom')  # 输出融合后的里程计到 /odom
            ]
        ),
        
        # 4. SLAM Toolbox - 使用融合后的里程计
        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',  # 同步模式
            name='slam_toolbox',
            output='screen',
            parameters=[slam_config, {'use_sim_time': use_sim_time}],
        ),
    ])