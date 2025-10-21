import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 获取您功能包的共享目录路径
    my_package_share_dir = get_package_share_directory('robot2_bringup') # <-- !! 修改为您自己的包名 !!

    # 声明可配置的参数
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    slam_params_file = LaunchConfiguration('slam_params_file')

    declare_use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation/Gazebo clock')
    
    declare_slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(my_package_share_dir, 'config', 'slam_toolbox_online_sync.yaml'),
        description='Full path to the SLAM Toolbox params file to use')

    # SLAM Toolbox 节点
    start_slam_toolbox_node = Node(
        parameters=[
          slam_params_file,
          {'use_sim_time': use_sim_time}
        ],
        package='slam_toolbox',
        executable='sync_slam_toolbox_node', # <-- 使用同步模式的节点
        name='slam_toolbox',
        output='screen')

    # 创建LaunchDescription并添加节点
    ld = LaunchDescription()

    ld.add_action(declare_use_sim_time_argument)
    ld.add_action(declare_slam_params_file_cmd)
    ld.add_action(start_slam_toolbox_node)

    return ld