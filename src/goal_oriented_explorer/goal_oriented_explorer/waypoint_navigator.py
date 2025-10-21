#!/usr/bin/env python3
"""
顺序路点导航器
按预定义顺序依次导航到多个路点
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
import math
from enum import Enum

class NavigationState(Enum):
    IDLE = 0
    NAVIGATING = 1
    COMPLETED = 2
    FAILED = 3

class WaypointNavigator(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')
        
        # ==================== 预定义路点列表 ====================
        self.waypoints = [
            # (0.0, 0.0),      # 路点 1：起点
            (0.7, 0.0),      # 路点 2：向右
            (0.7, -0.7),     # 路点 3：向下
            (1.4, -0.7),     # 路点 4：向右
            (1.4, 0.0),      # 路点 5：向上
            (2.1, 0.0),      # 路点 6：向右
            (2.1, -1.4),     # 路点 7：向下
            (1.4, -1.4),     # 路点 8：向左
            (1.4, -2.1),     # 路点 9：向下
            (2.1, -2.1),     # 路点 10：向右（终点）
        ]
        
        # ==================== 参数声明 ====================
        self.declare_parameter('goal_tolerance', 0.15)          # 到达容差（米）
        self.declare_parameter('auto_start', True)              # 自动开始
        self.declare_parameter('loop_navigation', False)        # 循环导航
        self.declare_parameter('wait_time_between_waypoints', 1.0)  # 路点间等待时间（秒）
        
        # 读取参数
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.auto_start = self.get_parameter('auto_start').value
        self.loop_navigation = self.get_parameter('loop_navigation').value
        self.wait_time = self.get_parameter('wait_time_between_waypoints').value
        
        # ==================== 状态变量 ====================
        self.current_pose = None
        self.current_waypoint_index = 0
        self.state = NavigationState.IDLE
        self.total_distance = 0.0
        self.start_time = None
        
        # ==================== 订阅器 ====================
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        
        # ==================== Action 客户端 ====================
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # ==================== 发布器（可视化）====================
        self.goal_pub = self.create_publisher(
            PoseStamped,
            '/current_waypoint',
            10
        )
        
        # ==================== 定时器 ====================
        self.wait_timer = None
        
        # ==================== 初始化 ====================
        self.get_logger().info('=' * 70)
        self.get_logger().info('🚀 Waypoint Navigator Initialized')
        self.get_logger().info('=' * 70)
        self.get_logger().info(f'📍 Total waypoints: {len(self.waypoints)}')
        self.get_logger().info(f'🎯 Goal tolerance: {self.goal_tolerance:.2f}m')
        self.get_logger().info(f'⏱️  Wait time: {self.wait_time:.1f}s')
        self.get_logger().info(f'🔄 Loop mode: {"ON" if self.loop_navigation else "OFF"}')
        self.get_logger().info('=' * 70)
        
        # 打印路点列表
        self.get_logger().info('📋 Waypoint List:')
        for i, (x, y) in enumerate(self.waypoints, 1):
            self.get_logger().info(f'   {i:2d}. ({x:5.2f}, {y:6.2f})')
        self.get_logger().info('=' * 70)
        
        # 自动开始
        if self.auto_start:
            self.get_logger().info('⏳ Waiting for odometry to start navigation...')
            self.create_timer(1.0, self.check_and_start)
    
    # ==================== 回调函数 ====================
    
    def odom_callback(self, msg):
        """里程计回调"""
        self.current_pose = Point()
        self.current_pose.x = msg.pose.pose.position.x
        self.current_pose.y = msg.pose.pose.position.y
        self.current_pose.z = 0.0
    
    def check_and_start(self):
        """检查并自动开始导航"""
        if self.current_pose is not None and self.state == NavigationState.IDLE:
            self.get_logger().info('🚀 Starting waypoint navigation...')
            self.start_time = self.get_clock().now()
            self.navigate_to_next_waypoint()
    
    # ==================== 导航控制 ====================
    
    def navigate_to_next_waypoint(self):
        """导航到下一个路点"""
        if self.current_waypoint_index >= len(self.waypoints):
            if self.loop_navigation:
                self.get_logger().info('🔄 Restarting from first waypoint...')
                self.current_waypoint_index = 0
            else:
                self.handle_navigation_completed()
                return
        
        # 获取目标路点
        target_x, target_y = self.waypoints[self.current_waypoint_index]
        
        # 计算距离（如果不是第一个路点）
        if self.current_pose is not None and self.current_waypoint_index > 0:
            prev_x, prev_y = self.waypoints[self.current_waypoint_index - 1]
            segment_dist = math.sqrt(
                (target_x - prev_x) ** 2 + (target_y - prev_y) ** 2
            )
            self.total_distance += segment_dist
        
        # 日志输出
        self.get_logger().info('─' * 70)
        self.get_logger().info(
            f'🎯 Navigating to Waypoint {self.current_waypoint_index + 1}/{len(self.waypoints)}: '
            f'({target_x:.2f}, {target_y:.2f})'
        )
        if self.current_pose:
            current_dist = math.sqrt(
                (target_x - self.current_pose.x) ** 2 + 
                (target_y - self.current_pose.y) ** 2
            )
            self.get_logger().info(f'📏 Distance to target: {current_dist:.2f}m')
        self.get_logger().info('─' * 70)
        
        # 创建导航目标
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = target_x
        goal_msg.pose.pose.position.y = target_y
        goal_msg.pose.pose.position.z = 0.0
        
        # 计算朝向（指向目标）
        if self.current_pose:
            yaw = math.atan2(
                target_y - self.current_pose.y,
                target_x - self.current_pose.x
            )
        else:
            yaw = 0.0
        
        goal_msg.pose.pose.orientation = self.yaw_to_quaternion(yaw)
        
        # 发布可视化
        self.goal_pub.publish(goal_msg.pose)
        
        # 发送导航目标
        self.state = NavigationState.NAVIGATING
        self.nav_client.wait_for_server()
        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)
    
    def goal_response_callback(self, future):
        """导航目标响应回调"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('❌ Goal rejected by navigation server!')
            self.state = NavigationState.FAILED
            return
        
        self.get_logger().info('✅ Goal accepted, navigating...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)
    
    def goal_result_callback(self, future):
        """导航结果回调"""
        status = future.result().status
        
        if status == 4:  # SUCCEEDED
            self.get_logger().info('✅ Waypoint reached successfully!')
            
            # 移动到下一个路点
            self.current_waypoint_index += 1
            
            # 等待后继续
            if self.wait_time > 0:
                self.get_logger().info(f'⏱️  Waiting {self.wait_time:.1f}s before next waypoint...')
                self.wait_timer = self.create_timer(
                    self.wait_time,
                    self.after_wait_callback
                )
            else:
                self.navigate_to_next_waypoint()
            
        elif status == 5:  # CANCELED
            self.get_logger().warn('⚠️  Navigation canceled!')
            self.state = NavigationState.FAILED
            
        elif status == 6:  # ABORTED
            self.get_logger().error('❌ Navigation aborted! Retrying...')
            # 重试当前路点
            self.create_timer(2.0, self.retry_current_waypoint)
        else:
            self.get_logger().error(f'❌ Unknown status: {status}')
            self.state = NavigationState.FAILED
    
    def after_wait_callback(self):
        """等待计时器回调"""
        if self.wait_timer:
            self.wait_timer.cancel()
            self.wait_timer.destroy()
            self.wait_timer = None
        
        self.navigate_to_next_waypoint()
    
    def retry_current_waypoint(self):
        """重试当前路点"""
        self.get_logger().info('🔄 Retrying current waypoint...')
        self.navigate_to_next_waypoint()
    
    def handle_navigation_completed(self):
        """处理导航完成"""
        self.state = NavigationState.COMPLETED
        
        elapsed_time = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        
        self.get_logger().info('🎉' * 35)
        self.get_logger().info('🎉 ALL WAYPOINTS COMPLETED! 🎉')
        self.get_logger().info('🎉' * 35)
        self.get_logger().info(f'📊 Statistics:')
        self.get_logger().info(f'   ✅ Waypoints completed: {len(self.waypoints)}')
        self.get_logger().info(f'   📏 Total distance: {self.total_distance:.2f}m')
        self.get_logger().info(f'   ⏱️  Total time: {elapsed_time:.1f}s')
        if elapsed_time > 0:
            avg_speed = self.total_distance / elapsed_time
            self.get_logger().info(f'   🚀 Average speed: {avg_speed:.3f}m/s')
        self.get_logger().info('🎉' * 35)
    
    # ==================== 工具函数 ====================
    
    @staticmethod
    def yaw_to_quaternion(yaw):
        """偏航角转四元数"""
        quat = Quaternion()
        quat.x = 0.0
        quat.y = 0.0
        quat.z = math.sin(yaw / 2.0)
        quat.w = math.cos(yaw / 2.0)
        return quat

def main(args=None):
    rclpy.init(args=args)
    node = WaypointNavigator()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('🛑 Shutting down waypoint navigator...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()