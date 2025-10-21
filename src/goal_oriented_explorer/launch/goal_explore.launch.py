import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    
    bringup_dir = get_package_share_directory('robot2_bringup')
    
    # 参数：入口和出口坐标
    entrance_x = LaunchConfiguration('entrance_x')
    entrance_y = LaunchConfiguration('entrance_y')
    exit_x = LaunchConfiguration('exit_x')
    exit_y = LaunchConfiguration('exit_y')
    
    # !! 新增参数：返回入口功能
    return_to_entrance = LaunchConfiguration('return_to_entrance')
    wait_time_at_exit = LaunchConfiguration('wait_time_at_exit')
    celebrate_at_exit = LaunchConfiguration('celebrate_at_exit')
    
    return LaunchDescription([
        
        # ==================== 参数声明 ====================
        DeclareLaunchArgument(
            'entrance_x',
            default_value='0.0',
            description='Entrance X coordinate in meters'
        ),
        DeclareLaunchArgument(
            'entrance_y',
            default_value='0.0',
            description='Entrance Y coordinate in meters'
        ),
        DeclareLaunchArgument(
            'exit_x',
            default_value='2.8',
            description='Exit X coordinate in meters'
        ),
        DeclareLaunchArgument(
            'exit_y',
            default_value='2.8',
            description='Exit Y coordinate in meters'
        ),
        
        # !! 新增参数声明
        DeclareLaunchArgument(
            'return_to_entrance',
            default_value='true',
            description='Whether to return to entrance after reaching exit'
        ),
        DeclareLaunchArgument(
            'wait_time_at_exit',
            default_value='3.0',
            description='Wait time at exit before returning (seconds)'
        ),
        DeclareLaunchArgument(
            'celebrate_at_exit',
            default_value='false',
            description='Whether to celebrate (spin) at exit'
        ),
        
        # # ==================== 1. SLAM 系统 ====================
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         os.path.join(bringup_dir, 'launch', 'maze_slam_no_ekf.launch.py')
        #     )
        # ),
        
        # # ==================== 2. 导航系统 ====================
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         os.path.join(bringup_dir, 'launch', 'navigation_only.launch.py')
        #     )
        # ),
        
        # ==================== 3. 目标导向探索节点 ====================
        Node(
            package='goal_oriented_explorer',
            executable='explorer_node',
            name='goal_oriented_explorer',
            output='screen',
            parameters=[{
                'entrance_x': entrance_x,
                'entrance_y': entrance_y,
                'exit_x': exit_x,
                'exit_y': exit_y,
                'goal_tolerance': 0.20,
                'frontier_check_interval': 3.0,
                'direction_bias_weight': 0.7,
                'min_frontier_distance': 0.3,
                'max_frontier_distance': 3.0,
                'frontier_cluster_radius': 0.3,
                
                # !! 新增参数
                'return_to_entrance': return_to_entrance,
                'wait_time_at_exit': wait_time_at_exit,
                'celebrate_at_exit': celebrate_at_exit,
            }],
            remappings=[
                ('/odom', '/odom'),
                ('/map', '/map'),
            ]
        ),
    ])