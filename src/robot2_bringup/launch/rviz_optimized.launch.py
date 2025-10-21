from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    
    bringup_dir = get_package_share_directory('robot2_bringup')
    rviz_config = os.path.join(bringup_dir, 'config', 'maze_slam.rviz')
    
    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{
                'use_sim_time': False
            }],
            # !! 设置进程优先级和资源限制
            prefix=['nice -n -10']  # 提高RViz2优先级
        ),
    ])