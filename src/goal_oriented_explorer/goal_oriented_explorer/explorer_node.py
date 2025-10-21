import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener
import math
import numpy as np
from enum import Enum
import time

class ExplorationState(Enum):
    IDLE = 0
    NAVIGATING = 1
    REACHED_EXIT = 2
    WAITING_AT_EXIT = 3
    RETURNING_TO_ENTRANCE = 4
    REACHED_ENTRANCE = 5
    STUCK = 6

class GoalOrientedExplorer(Node):
    def __init__(self):
        super().__init__('goal_oriented_explorer')
        
        # ==================== 参数声明 ====================
        self.declare_parameter('entrance_x', 0.0)
        self.declare_parameter('entrance_y', 0.0)
        self.declare_parameter('exit_x', 2.6)
        self.declare_parameter('exit_y', -2.6)
        self.declare_parameter('goal_tolerance', 0.20)
        self.declare_parameter('frontier_check_interval', 3.0)
        
        # !! 迷宫专用参数
        self.declare_parameter('max_segment_length', 0.5)      # 最大直线段长度（米）
        self.declare_parameter('corridor_width', 0.7)          # 走廊宽度（米）
        self.declare_parameter('inflation_clearance', 0.15)    # 膨胀层避让距离（米）
        self.declare_parameter('turn_detection_angle', 45.0)   # 拐角检测角度（度）
        self.declare_parameter('min_corridor_clearance', 0.25) # 最小走廊余量（米）
        
        # 原有参数（保留部分）
        self.declare_parameter('direction_bias_weight', 0.5)   # !! 降低方向偏好（迷宫中路径更重要）
        self.declare_parameter('min_frontier_distance', 0.2)   # !! 更短的最小距离
        self.declare_parameter('max_frontier_distance', 0.8)   # !! 更短的最大距离（避免长路径）
        self.declare_parameter('frontier_cluster_radius', 0.2)
        
        # 返回入口参数
        self.declare_parameter('return_to_entrance', True)
        self.declare_parameter('wait_time_at_exit', 5.0)
        self.declare_parameter('celebrate_at_exit', False)
        
        # 读取参数
        self.entrance = Point()
        self.entrance.x = self.get_parameter('entrance_x').value
        self.entrance.y = self.get_parameter('entrance_y').value
        
        self.exit = Point()
        self.exit.x = self.get_parameter('exit_x').value
        self.exit.y = self.get_parameter('exit_y').value
        
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.direction_bias = self.get_parameter('direction_bias_weight').value
        self.min_frontier_dist = self.get_parameter('min_frontier_distance').value
        self.max_frontier_dist = self.get_parameter('max_frontier_distance').value
        self.cluster_radius = self.get_parameter('frontier_cluster_radius').value
        
        # !! 迷宫参数
        self.max_segment_length = self.get_parameter('max_segment_length').value
        self.corridor_width = self.get_parameter('corridor_width').value
        self.inflation_clearance = self.get_parameter('inflation_clearance').value
        self.turn_detection_angle = math.radians(self.get_parameter('turn_detection_angle').value)
        self.min_corridor_clearance = self.get_parameter('min_corridor_clearance').value
        
        # 返回入口参数
        self.return_to_entrance = self.get_parameter('return_to_entrance').value
        self.wait_time_at_exit = self.get_parameter('wait_time_at_exit').value
        self.celebrate_at_exit = self.get_parameter('celebrate_at_exit').value
        
        # ==================== 状态变量 ====================
        self.current_map = None
        self.current_pose = None
        self.current_yaw = 0.0  # !! 新增：当前偏航角
        self.state = ExplorationState.IDLE
        self.last_goal = None
        self.visited_frontiers = []
        self.stuck_counter = 0
        
        # !! 新增：路径点队列（用于分段导航）
        self.waypoint_queue = []
        self.current_waypoint_index = 0
        
        # 等待和返回相关变量
        self.exit_reached_time = None
        self.mission_complete = False
        
        # ==================== 订阅器 ====================
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )
        
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        
        # ==================== TF ====================
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # ==================== Action 客户端 ====================
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # ==================== 定时器 ====================
        self.exploration_timer = self.create_timer(
            self.get_parameter('frontier_check_interval').value,
            self.exploration_loop
        )
        
        self.wait_timer = None
        
        # ==================== 发布器（可视化） ====================
        self.frontier_pub = self.create_publisher(
            PoseStamped,
            '/selected_frontier',
            10
        )
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('🚀 Maze Explorer Initialized (Straight-Line Optimized)')
        self.get_logger().info(f'📍 Entrance: ({self.entrance.x:.2f}, {self.entrance.y:.2f})')
        self.get_logger().info(f'🎯 Exit: ({self.exit.x:.2f}, {self.exit.y:.2f})')
        self.get_logger().info(f'📏 Max Segment: {self.max_segment_length:.2f}m')
        self.get_logger().info(f'🛤️  Corridor Width: {self.corridor_width:.2f}m')
        self.get_logger().info(f'🚧 Inflation Clearance: {self.inflation_clearance:.2f}m')
        self.get_logger().info('=' * 60)
    
    # ==================== 回调函数 ====================
    
    def map_callback(self, msg):
        """地图更新回调"""
        self.current_map = msg
        if self.current_map is not None:
            self.get_logger().info(
                f'📊 Map updated: {msg.info.width}x{msg.info.height}, '
                f'resolution={msg.info.resolution:.3f}m',
                throttle_duration_sec=5.0
            )
    
    def odom_callback(self, msg):
        """里程计回调"""
        self.current_pose = Point()
        self.current_pose.x = msg.pose.pose.position.x
        self.current_pose.y = msg.pose.pose.position.y
        
        # !! 提取当前偏航角
        from tf_transformations import euler_from_quaternion
        orientation = msg.pose.pose.orientation
        _, _, self.current_yaw = euler_from_quaternion([
            orientation.x, orientation.y, orientation.z, orientation.w
        ])
    
    # ==================== 主探索循环 ====================
    
    def exploration_loop(self):
        """主探索循环"""
        if self.current_map is None or self.current_pose is None:
            self.get_logger().warn('⏳ Waiting for map and odometry...', throttle_duration_sec=5.0)
            return
        
        if self.state == ExplorationState.NAVIGATING:
            return
        
        if self.state == ExplorationState.WAITING_AT_EXIT:
            return
        
        if self.state == ExplorationState.RETURNING_TO_ENTRANCE:
            return
        
        if self.state == ExplorationState.REACHED_ENTRANCE or self.mission_complete:
            return
        
        # 检查是否已到达出口
        if self.is_near_exit():
            self.handle_exit_reached()
            return
        
        # !! 尝试直接导航到出口（使用分段路径）
        if self.can_navigate_to_exit():
            self.get_logger().info('🎯 Clear path to exit detected!')
            self.navigate_with_segments(self.exit)
            return
        
        # !! 寻找最佳前沿点（保守策略）
        best_frontier = self.find_best_frontier_conservative()
        if best_frontier:
            self.get_logger().info(
                f'📍 Exploring frontier at ({best_frontier.x:.2f}, {best_frontier.y:.2f})'
            )
            self.navigate_with_segments(best_frontier)
        else:
            self.get_logger().warn('⚠️  No suitable frontier found')
            self.stuck_counter += 1
            
            if self.stuck_counter > 3:
                self.get_logger().error('❌ Stuck! No frontiers available.')
                self.state = ExplorationState.STUCK
    
    # ==================== 新增：保守的前沿检测策略 ====================
    
    def find_best_frontier_conservative(self):
        """寻找最佳前沿点（迷宫优化版）"""
        if self.current_map is None or self.current_pose is None:
            return None
        
        # 1. 检测所有前沿点
        raw_frontiers = self.detect_frontiers()
        if not raw_frontiers:
            return None
        
        self.get_logger().info(f'🔍 Detected {len(raw_frontiers)} raw frontier points')
        
        # 2. 过滤：只保留当前方向的前沿点（避免急转弯）
        direction_filtered = []
        for frontier in raw_frontiers:
            dist = self.distance(self.current_pose, frontier)
            if self.min_frontier_dist < dist < self.max_frontier_dist:
                # !! 检查是否在当前朝向的半圆范围内
                if self.is_in_current_direction(frontier):
                    # 检查是否在走廊中心附近
                    if self.is_in_corridor_center(frontier):
                        # 检查是否已访问
                        if not self.is_visited(frontier):
                            direction_filtered.append(frontier)
        
        if not direction_filtered:
            self.get_logger().warn('⚠️  No frontiers in current direction')
            # 回退：允许更大角度范围
            for frontier in raw_frontiers:
                dist = self.distance(self.current_pose, frontier)
                if self.min_frontier_dist < dist < self.max_frontier_dist:
                    if not self.is_visited(frontier):
                        direction_filtered.append(frontier)
        
        if not direction_filtered:
            return None
        
        self.get_logger().info(f'✅ {len(direction_filtered)} frontiers after filtering')
        
        # 3. 聚类
        clustered_frontiers = self.cluster_frontiers(direction_filtered)
        self.get_logger().info(f'📦 {len(clustered_frontiers)} frontiers after clustering')
        
        # 4. 选择最佳：优先选择距离近且方向一致的
        best_frontier = None
        best_score = -float('inf')
        
        for frontier in clustered_frontiers:
            score = self.calculate_conservative_score(frontier)
            
            if score > best_score:
                best_score = score
                best_frontier = frontier
        
        if best_frontier:
            self.get_logger().info(f'⭐ Best frontier score: {best_score:.3f}')
        
        return best_frontier
    
    def is_in_current_direction(self, point):
        """检查点是否在当前朝向的前方（±90°范围内）"""
        angle_to_point = math.atan2(
            point.y - self.current_pose.y,
            point.x - self.current_pose.x
        )
        angle_diff = abs(self.normalize_angle(angle_to_point - self.current_yaw))
        
        # 允许 ±90° 范围
        return angle_diff < math.pi / 2
    
    def is_in_corridor_center(self, point):
        """检查点是否在走廊中心区域（避开膨胀层）"""
        if self.current_map is None:
            return True
        
        grid_point = self.world_to_grid(point)
        if grid_point is None:
            return False
        
        gx, gy = grid_point
        
        # 检查周围是否有足够的自由空间
        clearance_cells = int(self.min_corridor_clearance / self.current_map.info.resolution)
        
        for dy in range(-clearance_cells, clearance_cells + 1):
            for dx in range(-clearance_cells, clearance_cells + 1):
                if not self.is_cell_free(gx + dx, gy + dy):
                    return False
        
        return True
    
    def calculate_conservative_score(self, frontier):
        """计算保守得分（优先距离近、方向一致）"""
        # 1. 距离因子（越近越好）
        dist = self.distance(self.current_pose, frontier)
        dist_score = 1.0 / (1.0 + dist)
        
        # 2. 方向因子（与当前朝向一致）
        angle_to_frontier = math.atan2(
            frontier.y - self.current_pose.y,
            frontier.x - self.current_pose.x
        )
        angle_diff = abs(self.normalize_angle(angle_to_frontier - self.current_yaw))
        direction_score = 1.0 - (angle_diff / math.pi)
        
        # 3. 出口方向因子（次要）
        exit_direction = math.atan2(
            self.exit.y - self.current_pose.y,
            self.exit.x - self.current_pose.x
        )
        angle_to_exit = abs(self.normalize_angle(angle_to_frontier - exit_direction))
        exit_score = 1.0 - (angle_to_exit / math.pi)
        
        # 综合得分（优先当前方向和距离）
        score = (
            0.5 * dist_score +           # 距离最重要
            0.3 * direction_score +       # 方向一致性
            0.2 * exit_score              # 出口方向（次要）
        )
        
        return score
    
    # ==================== 新增：分段导航策略 ====================
    
    def navigate_with_segments(self, target_point, is_returning=False):
        """使用分段路径导航（避免长路径和复杂转弯）
        
        Args:
            target_point: 最终目标点
            is_returning: 是否是返回模式
        """
        # !! 生成分段路径点
        waypoints = self.generate_waypoints(self.current_pose, target_point)
        
        if not waypoints:
            self.get_logger().warn('⚠️  Failed to generate waypoints, using direct path')
            self.navigate_to_goal(target_point, is_returning)
            return
        
        self.get_logger().info(f'🛤️  Generated {len(waypoints)} waypoints')
        
        # 只导航到第一个路径点（短距离）
        first_waypoint = waypoints[0]
        self.navigate_to_goal(first_waypoint, is_returning)
    
    def generate_waypoints(self, start, end):
        """生成分段路径点（直线分割）"""
        waypoints = []
        
        total_dist = self.distance(start, end)
        
        # 如果距离很短，直接返回终点
        if total_dist <= self.max_segment_length:
            return [end]
        
        # 计算需要分几段
        num_segments = int(math.ceil(total_dist / self.max_segment_length))
        
        for i in range(1, num_segments + 1):
            t = i / num_segments
            waypoint = Point()
            waypoint.x = start.x + t * (end.x - start.x)
            waypoint.y = start.y + t * (end.y - start.y)
            waypoint.z = 0.0
            
            # !! 检查路径点是否安全（避开膨胀层）
            if self.is_waypoint_safe(waypoint):
                waypoints.append(waypoint)
            else:
                self.get_logger().warn(f'⚠️  Waypoint {i} unsafe, adjusting...')
                # 尝试向走廊中心调整
                adjusted = self.adjust_to_corridor_center(waypoint)
                if adjusted:
                    waypoints.append(adjusted)
                else:
                    break  # 无法生成安全路径点
        
        return waypoints
    
    def is_waypoint_safe(self, point):
        """检查路径点是否安全（远离障碍物和膨胀层）"""
        if self.current_map is None:
            return True
        
        grid_point = self.world_to_grid(point)
        if grid_point is None:
            return False
        
        gx, gy = grid_point
        
        # 检查膨胀层边界
        inflation_cells = int(self.inflation_clearance / self.current_map.info.resolution)
        
        for dy in range(-inflation_cells, inflation_cells + 1):
            for dx in range(-inflation_cells, inflation_cells + 1):
                if not self.is_cell_free(gx + dx, gy + dy):
                    return False
        
        return True
    
    def adjust_to_corridor_center(self, point):
        """将点调整到走廊中心（如果可能）"""
        if self.current_map is None:
            return None
        
        grid_point = self.world_to_grid(point)
        if grid_point is None:
            return None
        
        gx, gy = grid_point
        
        # 在小范围内搜索最安全的位置
        search_radius = 5  # 格子数
        best_point = None
        best_clearance = 0
        
        for dy in range(-search_radius, search_radius + 1):
            for dx in range(-search_radius, search_radius + 1):
                test_x = gx + dx
                test_y = gy + dy
                
                if self.is_cell_free(test_x, test_y):
                    # 计算到最近障碍物的距离
                    clearance = self.get_clearance(test_x, test_y)
                    if clearance > best_clearance:
                        best_clearance = clearance
                        best_point = (test_x, test_y)
        
        if best_point:
            return self.grid_to_world(best_point[0], best_point[1])
        
        return None
    
    def get_clearance(self, gx, gy):
        """计算格子到最近障碍物的距离"""
        if self.current_map is None:
            return 0.0
        
        max_search = 10  # 最大搜索半径（格子）
        
        for radius in range(1, max_search + 1):
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    if abs(dx) == radius or abs(dy) == radius:
                        if not self.is_cell_free(gx + dx, gy + dy):
                            return radius * self.current_map.info.resolution
        
        return max_search * self.current_map.info.resolution
    
    # ==================== 出口和入口处理 ====================
    
    def handle_exit_reached(self):
        """处理到达出口"""
        self.state = ExplorationState.REACHED_EXIT
        self.get_logger().info('🎉' * 20)
        self.get_logger().info('🎉 SUCCESS! Reached EXIT!')
        self.get_logger().info('🎉' * 20)
        
        self.exit_reached_time = self.get_clock().now()
        
        if self.celebrate_at_exit:
            self.get_logger().info('🎊 Celebrating at exit...')
        
        if self.return_to_entrance:
            self.get_logger().info(f'⏱️  Waiting {self.wait_time_at_exit:.1f}s at exit...')
            self.state = ExplorationState.WAITING_AT_EXIT
            
            self.wait_timer = self.create_timer(
                self.wait_time_at_exit,
                self.start_return_to_entrance
            )
        else:
            self.mission_complete = True
            self.exploration_timer.cancel()
            self.get_logger().info('✅ Mission Complete!')
    
    def start_return_to_entrance(self):
        """开始返回入口"""
        if self.wait_timer:
            self.wait_timer.cancel()
            self.wait_timer.destroy()
            self.wait_timer = None
        
        self.get_logger().info('🔙' * 20)
        self.get_logger().info('🔙 Returning to ENTRANCE...')
        self.get_logger().info('🔙' * 20)
        
        self.state = ExplorationState.RETURNING_TO_ENTRANCE
        self.navigate_with_segments(self.entrance, is_returning=True)
    
    def handle_entrance_reached(self):
        """处理到达入口"""
        self.state = ExplorationState.REACHED_ENTRANCE
        self.mission_complete = True
        
        self.get_logger().info('🏁' * 20)
        self.get_logger().info('🏁 SUCCESS! Returned to ENTRANCE!')
        self.get_logger().info('🏁 MISSION COMPLETE!')
        self.get_logger().info('🏁' * 20)
        
        self.exploration_timer.cancel()
    
    # ==================== 判断函数 ====================
    
    def is_near_exit(self):
        """检查是否接近出口"""
        if self.current_pose is None:
            return False
        
        distance = self.distance(self.current_pose, self.exit)
        return distance < self.goal_tolerance
    
    def is_near_entrance(self):
        """检查是否接近入口"""
        if self.current_pose is None:
            return False
        
        distance = self.distance(self.current_pose, self.entrance)
        return distance < self.goal_tolerance
    
    def can_navigate_to_exit(self):
        """检查是否可以直接导航到出口"""
        if self.current_map is None or self.current_pose is None:
            return False
        
        # !! 使用分段检查（而不是一次性检查整条路径）
        waypoints = self.generate_waypoints(self.current_pose, self.exit)
        if not waypoints:
            return False
        
        # 只检查第一段是否畅通
        first_segment_clear = self.is_path_clear(self.current_pose, waypoints[0])
        return first_segment_clear
    
    def is_path_clear(self, start, end):
        """Bresenham 射线检测路径是否畅通"""
        if self.current_map is None:
            return False
        
        start_grid = self.world_to_grid(start)
        end_grid = self.world_to_grid(end)
        
        if start_grid is None or end_grid is None:
            return False
        
        line_points = self.bresenham_line(start_grid, end_grid)
        
        for gx, gy in line_points:
            if not self.is_cell_free(gx, gy):
                return False
        
        return True
    
    # ==================== 前沿检测（保留原逻辑）====================
    
    def detect_frontiers(self):
        """检测前沿点"""
        if self.current_map is None:
            return []
        
        frontiers = []
        width = self.current_map.info.width
        height = self.current_map.info.height
        
        # !! 更密集的采样（迷宫中细节更重要）
        step = 1  # 每个单元都检查
        for y in range(1, height - 1, step):
            for x in range(1, width - 1, step):
                if not self.is_cell_free(x, y):
                    continue
                
                has_unknown = False
                for dy in [-1, 0, 1]:
                    for dx in [-1, 0, 1]:
                        if dx == 0 and dy == 0:
                            continue
                        if self.is_cell_unknown(x + dx, y + dy):
                            has_unknown = True
                            break
                    if has_unknown:
                        break
                
                if has_unknown:
                    world_point = self.grid_to_world(x, y)
                    if world_point:
                        frontiers.append(world_point)
        
        return frontiers
    
    def cluster_frontiers(self, frontiers):
        """聚类前沿点"""
        if not frontiers:
            return []
        
        clustered = []
        used = [False] * len(frontiers)
        
        for i, frontier in enumerate(frontiers):
            if used[i]:
                continue
            
            cluster = [frontier]
            used[i] = True
            
            for j, other in enumerate(frontiers):
                if used[j]:
                    continue
                if self.distance(frontier, other) < self.cluster_radius:
                    cluster.append(other)
                    used[j] = True
            
            center = Point()
            center.x = sum(p.x for p in cluster) / len(cluster)
            center.y = sum(p.y for p in cluster) / len(cluster)
            clustered.append(center)
        
        return clustered
    
    def is_visited(self, frontier):
        """检查前沿点是否已访问"""
        for visited in self.visited_frontiers:
            if self.distance(frontier, visited) < self.cluster_radius:
                return True
        return False
    
    # ==================== 导航控制 ====================
    
    def navigate_to_goal(self, goal_point, is_returning=False):
        """发送导航目标"""
        self.state = ExplorationState.NAVIGATING
        self.stuck_counter = 0
        
        if not is_returning and goal_point != self.exit:
            self.visited_frontiers.append(goal_point)
        
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = goal_point.x
        goal_msg.pose.pose.position.y = goal_point.y
        goal_msg.pose.pose.position.z = 0.0
        
        # !! 朝向目标方向（保持直线行进）
        yaw = math.atan2(
            goal_point.y - self.current_pose.y,
            goal_point.x - self.current_pose.x
        )
        goal_msg.pose.pose.orientation = self.yaw_to_quaternion(yaw)
        
        self.frontier_pub.publish(goal_msg.pose)
        
        self.nav_client.wait_for_server()
        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(
            lambda f: self.goal_response_callback(f, is_returning)
        )
        
        self.last_goal = goal_point
    
    def goal_response_callback(self, future, is_returning=False):
        """导航目标响应回调"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('❌ Goal rejected')
            self.state = ExplorationState.IDLE
            return
        
        self.get_logger().info('✅ Goal accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self.goal_result_callback(f, is_returning)
        )
    
    def goal_result_callback(self, future, is_returning=False):
        """导航结果回调"""
        status = future.result().status
        
        if status == 4:  # SUCCEEDED
            self.get_logger().info('✅ Navigation succeeded')
            
            if is_returning and self.is_near_entrance():
                self.handle_entrance_reached()
                return
            
        elif status == 5:
            self.get_logger().warn('⚠️  Navigation canceled')
        elif status == 6:
            self.get_logger().error('❌ Navigation aborted')
        
        self.state = ExplorationState.IDLE
    
    # ==================== 坐标转换和工具函数 ====================
    
    def world_to_grid(self, point):
        """世界坐标 → 栅格坐标"""
        if self.current_map is None:
            return None
        
        resolution = self.current_map.info.resolution
        origin_x = self.current_map.info.origin.position.x
        origin_y = self.current_map.info.origin.position.y
        
        gx = int((point.x - origin_x) / resolution)
        gy = int((point.y - origin_y) / resolution)
        
        if 0 <= gx < self.current_map.info.width and 0 <= gy < self.current_map.info.height:
            return (gx, gy)
        return None
    
    def grid_to_world(self, gx, gy):
        """栅格坐标 → 世界坐标"""
        if self.current_map is None:
            return None
        
        resolution = self.current_map.info.resolution
        origin_x = self.current_map.info.origin.position.x
        origin_y = self.current_map.info.origin.position.y
        
        point = Point()
        point.x = gx * resolution + origin_x + resolution / 2.0
        point.y = gy * resolution + origin_y + resolution / 2.0
        point.z = 0.0
        
        return point
    
    def is_cell_free(self, gx, gy):
        """检查栅格单元是否空闲"""
        idx = gy * self.current_map.info.width + gx
        if 0 <= idx < len(self.current_map.data):
            return 0 <= self.current_map.data[idx] < 10
        return False
    
    def is_cell_unknown(self, gx, gy):
        """检查栅格单元是否未知"""
        idx = gy * self.current_map.info.width + gx
        if 0 <= idx < len(self.current_map.data):
            return self.current_map.data[idx] == -1
        return False
    
    def bresenham_line(self, start, end):
        """Bresenham 直线算法"""
        x0, y0 = start
        x1, y1 = end
        points = []
        
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        
        while True:
            points.append((x0, y0))
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy
        
        return points
    
    @staticmethod
    def distance(p1, p2):
        """计算欧氏距离"""
        dx = p1.x - p2.x
        dy = p1.y - p2.y
        return math.sqrt(dx * dx + dy * dy)
    
    @staticmethod
    def normalize_angle(angle):
        """归一化角度到 [-π, π]"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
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
    node = GoalOrientedExplorer()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('🛑 Shutting down explorer...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()