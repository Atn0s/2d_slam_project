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
    slam_config = os.path.join(bringup_dir, 'config', 'slam_toolbox.yaml')
    
    # Launch 参数
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # ===================================================================
    # 机器人的基础TF和传感器驱动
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

    # imu_serial = Node(
    #     package='robot2_imu_serial', 
    #     executable='imu_serial_node', 
    #     output='screen',
    #     parameters=[{
    #         'port': '/dev/rfcomm0',
    #         'baudrate': 115200,
    #         'frame_id': 'imu_link',
    #         'gyro_in_deg': True,
    #         'accel_in_g': True,
    #         'yaw_deadband': 0.02,
    #         'yaw_lpf_alpha': 0.85,
    #         'lin_deadband': 0.05,
    #         'ang_deadband': 0.10,
    #         'ang_turn_priority': 0.4,
    #         'cmd_timeout': 0.3,
    #         'keepalive_hz': 2.0,
    #         'invert_forward': False,
    #         'invert_turn': False,
    #         'endline': '\n',
    #         'print_tx': False
    #     }]
    # )
    
    return LaunchDescription([
        
        # 参数声明
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),
        
        # 0. 静态TF变换
        static_tf_laser,
        static_tf_imu,
        
        # 1. IMU驱动节点
        # imu_serial,
        
        # 2. RF2O 激光里程计 - !! 修改为发布 TF 和使用 /odom 话题
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom',           # 直接输出到 /odom
                'publish_tf': True,              # !! 改为 True，让 RF2O 发布 TF
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'init_pose_from_topic': '',
                'freq': 20.0
            }],
        ),
        
        # 3. SLAM Toolbox - 直接使用 RF2O 的里程计
        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_config, {'use_sim_time': use_sim_time}],
        ),
    ])