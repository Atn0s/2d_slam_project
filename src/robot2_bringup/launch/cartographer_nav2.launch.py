import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = get_package_share_directory('robot2_bringup')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    static_tf_laser = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['-0.05','0','0.10','0','0','0','base_link','laser_frame'], output='screen'
    )
    static_tf_imu = Node(
        package='tf2_ros', executable='static_transform_publisher',
        # 若 IMU 绕Z反向安装，保持 yaw=pi；否则改为 0
        arguments=['0.13','0','0','0','0','3.141592653589793','base_link','imu_link'], output='screen'
    )

    # IMU滤波
    # imu_filter = Node(
    #     package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
    #     parameters=[{'use_mag': False, 'publish_tf': False, 'world_frame': 'enu', 'gain': 0.03}],
    #     remappings=[('/imu/data_raw', '/imu/raw'), ('/imu/data', '/imu/data')]
    # )

    # Cartographer
    cartographer = Node(
        package='cartographer_ros', executable='cartographer_node', output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=['-configuration_directory', os.path.join(pkg_share, 'config'),
                   '-configuration_basename', 'cartographer_2d.lua'],
        remappings=[('scan', '/scan'), ('imu', '/imu/raw')]
    )

    occupancy_grid = Node(
        package='cartographer_ros', executable='cartographer_occupancy_grid_node', output='screen',
        parameters=[{'resolution': 0.05, 'publish_period_sec': 0.5}],
    )

    # 仅启动 Nav2（无 slam_toolbox、无 map_server）
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'params_file': nav2_params,
            'use_sim_time': 'false'
        }.items()
    )

    # IMU串口（复用同一串口接收IMU与下发F/B/L/R/S）
    imu_serial = Node(
        package='robot2_imu_serial', executable='imu_serial_node', output='screen',
        parameters=[{
            'port': '/dev/rfcomm0',
            'baudrate': 115200,
            'frame_id': 'imu_link',
            'gyro_in_deg': True,
            'accel_in_g': True,
            'yaw_deadband': 0.02,         # IMU去抖
            'yaw_lpf_alpha': 0.85,

            # 以下为 /cmd_vel → F/B/L/R/S 桥接参数
            'lin_deadband': 0.05,         # m/s
            'ang_deadband': 0.10,         # rad/s
            'ang_turn_priority': 0.4,     # rad/s，超过则优先原地转
            'cmd_timeout': 0.3,           # s，无新命令自动S
            'keepalive_hz': 2.0,          # 心跳（<=0关闭）
            'invert_forward': False,      # 前后翻转
            'invert_turn': False,         # 左右翻转
            'endline': '\n',              # 串口结束符
            'print_tx': False             # 设为True可在终端打印下发指令
        }]
    )

    # 不再单独启动 cmd_bridge，避免重复打开串口
    return LaunchDescription([
        static_tf_laser,
        static_tf_imu,
        imu_serial,
        # imu_filter,
        cartographer,
        occupancy_grid,
        # nav2,
    ])