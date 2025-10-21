import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

def generate_launch_description():
    my_package_share_dir = get_package_share_directory('robot2_bringup') # <-- !! 修改为您自己的包名 !!

    # 1. 包含您现有的机器人启动文件 (雷达, IMU, TF)
    robot_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_package_share_dir, 'launch', 'robot_bringup.launch.py')
        )
    )

    # 2. 包含我们刚刚创建的SLAM Toolbox启动文件
    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_package_share_dir, 'launch', 'online_slam.launch.py')
        )
    )

    # 3. 启动RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(my_package_share_dir, 'rviz', 'slam_nav.rviz')], # <-- 指定一个RViz配置文件
        output='screen'
    )

    return LaunchDescription([
        robot_bringup_launch,
        slam_toolbox_launch,
        rviz_node
    ])