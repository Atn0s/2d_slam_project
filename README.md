0.开机首先配置两个蓝牙：
sudo rfcomm bind 0 04:25:01:20:02:8D 1
sudo rfcomm bind 1 04:25:01:20:02:93 1
关机之前这个配置会一直保存，因此只需配置一次即可

以下是程序启动命令，必须按顺序确保每一步都确实执行完成后进入下一步，所有终端打开之后先执行一遍  source install/setup.bash
1.打开第一个终端，输入以下命令：
ros2 launch rplidar_ros view_rplidar_c1_launch.py

终端出现以下内容：
[rplidar_node-1] [INFO] [1760969626.733194398] [rplidar_node]: RPLidar S/N: 7C8BE195C1E79ED8B5E29EF1F85C4A7D
[rplidar_node-1] [INFO] [1760969626.733354040] [rplidar_node]: Firmware Ver: 1.02
[rplidar_node-1] [INFO] [1760969626.733369927] [rplidar_node]: Hardware Rev: 18
[rplidar_node-1] [INFO] [1760969626.818493554] [rplidar_node]: RPLidar health status : 0
[rplidar_node-1] [INFO] [1760969626.818786864] [rplidar_node]: RPLidar health status : OK.
[rplidar_node-1] [INFO] [1760969626.904500017] [rplidar_node]: Start
[rplidar_node-1] [INFO] [1760969628.956552242] [rplidar_node]: current scan mode: Standard, sample rate: 5 Khz, max_distance: 16.0 m, scan frequency:10.0 Hz,
从rviz里面里面能够看到闪烁点云表明成功执行，否则按ctrl+C关闭终端同时迅速重启或小车重新上电，这是蓝牙连接超时的问题。

2.确认第一步无误后新开终端执行第二步：
ros2 launch robot2_bringup maze_slam_no_ekf.launch.py

终端中出现具体数值即可：
[rf2o_laser_odometry_node-3] [INFO] [1760970164.303043122] [rf2o_laser_odometry]: [rf2o] execution time (ms): 12.937223
[rf2o_laser_odometry_node-3] [INFO] [1760970164.303176799] [rf2o_laser_odometry]: [rf2o] LASERodom = [0.711193 -3.505015 3.035253]
[rf2o_laser_odometry_node-3] [INFO] [1760970164.303194734] [rf2o_laser_odometry]: BASEodom = [0.760910 -3.510322 -0.106340]
这一步一般不会有问题。

3.确认第二步无误后新开终端执行第三步：
ros2 launch robot2_bringup navigation_only.launch.py

终端中最后出现蓝色的输出内容：
[lifecycle_manager-8] [INFO] [1760972032.316200597] [lifecycle_manager_navigation]: Managed nodes are active
[lifecycle_manager-8] [INFO] [1760972032.316211688] [lifecycle_manager_navigation]: Creating bond timer...
一般没问题，如果有，ctrl+C重开

4.确认第三步无误后新开终端执行第四步
ros2 run robot2_imu_serial scaled_velocity_node

终端中出现以下内容：
[INFO] [1760972110.636900415] [scaled_velocity_node]: 速度控制串口已打开: /dev/rfcomm0 @ 115200 baud
这一步一般不会有问题。

5.slam可视化界面：
ros2 launch nav2_bringup rviz_launch.py

应该能够清晰看到slam界面

6.导航点发布节点：
ros2 run goal_oriented_explorer waypoint_navigator

这是最后一步，很快小车应该就能够正常启动。
