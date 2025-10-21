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
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    slam_config = os.path.join(bringup_dir, 'config', 'slam_toolbox.yaml')
    nav2_config = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')
    
    # Launch 参数
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    autostart = LaunchConfiguration('autostart', default='true')
    
    # ===================================================================
    # 机器人的基础TF和传感器驱动
    # ===================================================================
    static_tf_laser = Node(
        package='tf2_ros', 
        executable='static_transform_publisher',
        arguments=['-0.05','0','0.10','0','0','0','base_link','laser_frame'], 
        output='screen'
    )
    
    static_tf_imu = Node(
        package='tf2_ros', 
        executable='static_transform_publisher',
        arguments=['0.13','0','0','0','0','3.141592653589793','base_link','imu_link'], 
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
            
            # !! 针对 Nav2 优化的参数
            'lin_deadband': 0.03,
            'ang_deadband': 0.08,
            'ang_turn_priority': 0.25,
            'cmd_timeout': 0.5,
            'keepalive_hz': 5.0,
            'cmd_debounce_count': 2,
            'invert_forward': False,
            'invert_turn': False,
            'endline': '\n',
            'print_tx': True
        }]
    )
    
    # RF2O 激光里程计
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom',
            'publish_tf': True,
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 10.0
        }],
    )
    
    # SLAM Toolbox
    slam_node = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config, {'use_sim_time': use_sim_time}],
    )
    
    # !! Nav2 导航栈
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': nav2_config
        }.items()
    )
    
    return LaunchDescription([
        
        # 参数声明
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically startup the nav2 stack'
        ),
        
        # 0. 静态TF变换
        static_tf_laser,
        static_tf_imu,
        
        # 1. 传感器驱动
        imu_serial,
        
        # 2. 里程计
        rf2o_node,
        
        # 3. SLAM
        slam_node,
        
        # 4. Nav2 导航栈
        # nav2_launch,
    ])