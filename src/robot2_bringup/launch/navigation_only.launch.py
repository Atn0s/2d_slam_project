from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    
    # ==================== 配置文件路径 ====================
    bringup_dir = get_package_share_directory('robot2_bringup')
    
    # RPP 配置文件
    nav2_params = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')
    
    # !! 自定义行为树
    default_bt_xml = os.path.join(bringup_dir, 'config', 'navigate_w_replanning_and_recovery.xml')
    
    # ==================== Nav2 导航 ====================
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'params_file': nav2_params,
            'default_bt_xml_filename': default_bt_xml,  # !! 指定行为树
            'autostart': 'true',
        }.items()
    )
    
    # ==================== IMU + 速度控制 ====================
    imu_serial = Node(
        package='robot2_imu_serial', 
        executable='imu_yaw_serial_node',
        output='screen',
        parameters=[{
            'port': '/dev/rfcomm0',
            'baudrate': 115200,
            'frame_id': 'imu_link',
            'gyro_in_deg': True,
            'accel_in_g': True,
            'yaw_deadband': 0.02,
            'yaw_lpf_alpha': 0.9,
            'use_pwm_control': False,
        }]
    )
    
    scaled_velocity = Node(
        package='robot2_imu_serial',
        executable='scaled_velocity_node',
        output='screen',
        parameters=[{
            'port': '/dev/rfcomm0',
            'baudrate': 115200,
            'timeout_ms': 200,
            'endline': '\n',
            'print_tx': False,
            
            'lin_threshold': 0.020,
            'ang_threshold': 0.10,
            'ang_priority': 0.25,
            
            'stable_count': 4,
            'cmd_timeout': 0.5,
            'send_frequency': 20.0,
            
            'invert_forward': False,
            'invert_turn': False,
        }]
    )
    
    return LaunchDescription([
        nav2_bringup,
        # imu_serial,
        # scaled_velocity,
    ])