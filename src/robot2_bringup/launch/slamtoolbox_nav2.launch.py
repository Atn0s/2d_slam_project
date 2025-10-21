import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = get_package_share_directory('robot2_bringup')
    
    #
    # ===================================================================
    # 新增: 定义SLAM Toolbox配置文件的路径
    # ===================================================================
    slam_params_file = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')

    #
    # ===================================================================
    # 保持不变: 机器人的基础TF和传感器驱动
    # ===================================================================
    static_tf_laser = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['-0.05','0','0.10','0','0','0','base_link','laser_frame'], output='screen'
    )
    static_tf_imu = Node(
        package='tf2_ros', executable='static_transform_publisher',
        # 若 IMU 绕Z反向安装，保持 yaw=pi；否则改为 0
        arguments=['0.13','0','0','0','0','3.141592653589793','base_link','imu_link'], output='screen'
    )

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
            # ... (其他机器人控制参数保持不变) ...
            'lin_deadband': 0.05,
            'ang_deadband': 0.10,
            'ang_turn_priority': 0.4,
            'cmd_timeout': 0.3,
            'keepalive_hz': 2.0,
            'invert_forward': False,
            'invert_turn': False,
            'endline': '\n',
            'print_tx': False
        }]
    )

    #
    # ===================================================================
    # 替换部分: 移除Cartographer, 添加SLAM Toolbox
    # ===================================================================
    #
    # --- 被移除的Cartographer节点 ---
    # cartographer = Node(...)
    # occupancy_grid = Node(...)
    
    # --- 新增的SLAM Toolbox节点 ---
    slam_toolbox = Node(
        package='slam_toolbox', 
        #
        # !! 关键 !!: 使用同步模式的节点，用于在线建图
        #
        executable='sync_slam_toolbox_node', 
        output='screen',
        name='slam_toolbox',
        parameters=[
            slam_params_file,
            {'use_sim_time': False}
        ]
        # 注意: 我们没有使用remappings，因为话题名已经在YAML文件中指定了
    )


    # ===================================================================
    # Nav2部分 (您可以取消注释来同时启动导航)
    # ===================================================================
    # nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    # nav2 = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
    #     ),
    #     launch_arguments={
    #         'params_file': nav2_params,
    #         'use_sim_time': 'false'
    #     }.items()
    # )

    return LaunchDescription([
        static_tf_laser,
        static_tf_imu,
        imu_serial,
        slam_toolbox, # <-- 使用新的SLAM Toolbox节点
        # nav2,
    ])