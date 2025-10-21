// Copyright (c) 2022 Joshua Wallace
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "behavior_ext_plugins/back_up_twz_free_action.hpp"
#include <cmath>

namespace nav2_behaviors
{

  void BackUpTwzFree::onConfigure()
  {
    // !! 获取 node 的 SharedPtr
    auto node = node_.lock();
    if (!node)
    {
      throw std::runtime_error("Failed to lock node");
    }

    // 声明参数
    node->declare_parameter("robot_radius", rclcpp::ParameterValue(0.20));
    node->declare_parameter("max_radius", rclcpp::ParameterValue(1.0));
    node->declare_parameter("free_threshold", rclcpp::ParameterValue(5));
    node->declare_parameter("cost_threshold", rclcpp::ParameterValue(0.1));
    node->declare_parameter("service_name", rclcpp::ParameterValue("local_costmap/get_costmap"));
    node->declare_parameter("visualization", rclcpp::ParameterValue(true));

    // 获取参数
    node->get_parameter("robot_radius", robot_radius_);
    node->get_parameter("max_radius", max_radius_);
    node->get_parameter("free_threshold", free_threshold_);
    node->get_parameter("cost_threshold", cost_threshold_);
    node->get_parameter("service_name", service_name_);
    node->get_parameter("visualization", visualization_);

    // 创建服务客户端
    costmap_client_ = node->create_client<nav2_msgs::srv::GetCostmap>(service_name_);

    // 创建可视化发布器
    if (visualization_)
    {
      marker_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
          "back_up_twz_free_markers", 10);
    }

    RCLCPP_INFO(node->get_logger(),
                "BackUpTwzFree configured with robot_radius=%.2f, max_radius=%.2f, free_threshold=%d",
                robot_radius_, max_radius_, free_threshold_);
  }

  Status BackUpTwzFree::onRun(const std::shared_ptr<const BackUpAction::Goal> command)
  {
    auto node = node_.lock();
    if (!node)
    {
      return Status::FAILED;
    }

    // 保存初始位置
    if (!nav2_util::getCurrentPose(
            initial_pose_, *tf_, global_frame_, robot_base_frame_,
            transform_tolerance_))
    {
      RCLCPP_ERROR(node->get_logger(), "Initial robot pose is not available.");
      return Status::FAILED;
    }

    RCLCPP_INFO(node->get_logger(), "Initial robot pose: (%.2f, %.2f, %.2f)",
                initial_pose_.pose.position.x,
                initial_pose_.pose.position.y,
                tf2::getYaw(initial_pose_.pose.orientation));

    // ==================== 1. 调用代价地图服务 ====================
    auto request = std::make_shared<nav2_msgs::srv::GetCostmap::Request>();

    // 等待服务可用
    if (!costmap_client_->wait_for_service(std::chrono::seconds(1)))
    {
      RCLCPP_ERROR(node->get_logger(), "Costmap service not available");
      return Status::FAILED;
    }

    // 发送同步请求（阻塞等待）
    auto future_result = costmap_client_->async_send_request(request);

    // !! 关键修改：使用 wait_for() 而不是 spin_until_future_complete()
    auto wait_status = future_result.wait_for(std::chrono::seconds(5));

    if (wait_status != std::future_status::ready)
    {
      RCLCPP_ERROR(node->get_logger(), "Costmap service timeout");
      return Status::FAILED;
    }

    auto response = future_result.get();
    if (!response)
    {
      RCLCPP_ERROR(node->get_logger(), "Costmap service returned null response");
      return Status::FAILED;
    }

    // ==================== 2. 解析代价地图 ====================
    const auto &costmap = response->map;
    unsigned int width = costmap.metadata.size_x;
    unsigned int height = costmap.metadata.size_y;
    double resolution = costmap.metadata.resolution;
    double origin_x = costmap.metadata.origin.position.x;
    double origin_y = costmap.metadata.origin.position.y;

    RCLCPP_INFO(node->get_logger(),
                "Costmap: %u x %u, resolution: %.2f, origin: (%.2f, %.2f)",
                width, height, resolution, origin_x, origin_y);

    // ==================== 3. 搜索自由空间 ====================
    double robot_x = initial_pose_.pose.position.x;
    double robot_y = initial_pose_.pose.position.y;

    std::vector<geometry_msgs::msg::Point> free_points;
    size_t free_space_count = 0;
    bool free_space_found = false;
    double search_radius = robot_radius_;

    while (!free_space_found && search_radius <= max_radius_)
    {
      free_space_count = 0;
      free_points.clear();

      for (size_t i = 0; i < width; ++i)
      {
        for (size_t j = 0; j < height; ++j)
        {
          double wx = origin_x + (i + 0.5) * resolution;
          double wy = origin_y + (j + 0.5) * resolution;
          double dist = std::hypot(wx - robot_x, wy - robot_y);

          if (dist > search_radius)
            continue;

          size_t index = j * width + i;
          if (index >= costmap.data.size())
            continue;

          uint8_t cost = costmap.data[index];

          if (cost < static_cast<uint8_t>(cost_threshold_ * 255))
          {
            free_space_count++;
            geometry_msgs::msg::Point point;
            point.x = wx;
            point.y = wy;
            point.z = 0.0;
            free_points.push_back(point);
          }
        }
      }

      if (free_space_count >= free_threshold_)
      {
        free_space_found = true;
        RCLCPP_INFO(node->get_logger(), "Free space found at radius: %.2f (count: %zu)",
                    search_radius, free_space_count);
      }
      else
      {
        RCLCPP_INFO(node->get_logger(), "Free space not found at radius: %.2f (count: %zu)",
                    search_radius, free_space_count);
        search_radius += 0.1;
      }
    }

    if (!free_space_found)
    {
      RCLCPP_ERROR(node->get_logger(), "No free space found within max_radius: %.2f", max_radius_);
      return Status::FAILED;
    }

    // ==================== 4. 计算自由空间中心 ====================
    double avg_x = 0.0;
    double avg_y = 0.0;
    for (const auto &point : free_points)
    {
      avg_x += point.x;
      avg_y += point.y;
    }
    avg_x /= free_points.size();
    avg_y /= free_points.size();

    RCLCPP_INFO(node->get_logger(), "Free space center: (%.2f, %.2f)", avg_x, avg_y);

    // ==================== 5. 计算脱困方向 ====================
    double robot_yaw = tf2::getYaw(initial_pose_.pose.orientation);
    double angle_to_free_space = std::atan2(avg_y - robot_y, avg_x - robot_x);

    double angle_diff = angle_to_free_space - robot_yaw;
    while (angle_diff > M_PI)
      angle_diff -= 2.0 * M_PI;
    while (angle_diff < -M_PI)
      angle_diff += 2.0 * M_PI;

    RCLCPP_INFO(node->get_logger(),
                "Backing up towards free space at angle %.1f deg (robot_yaw=%.1f, target=%.1f)",
                angle_diff * 180.0 / M_PI,
                robot_yaw * 180.0 / M_PI,
                angle_to_free_space * 180.0 / M_PI);

    // ==================== 6. 设置运动参数 ====================
    command_x_ = command->target.x;
    command_speed_ = command->speed;

    // 计算速度分量（朝自由空间方向后退）
    // !! 注意：后退是负方向
    twist_x_ = -std::cos(angle_diff) * command_speed_;
    twist_y_ = -std::sin(angle_diff) * command_speed_;

    command_time_allowance_ = command->time_allowance;
    end_time_ = node->now() + command_time_allowance_;

    // ==================== 7. 可视化 ====================
    if (visualization_ && marker_pub_)
    {
      visualization_msgs::msg::MarkerArray markers;

      // 红色点：自由空间
      visualization_msgs::msg::Marker free_space_marker;
      free_space_marker.header.frame_id = global_frame_;
      free_space_marker.header.stamp = node->now();
      free_space_marker.ns = "free_space";
      free_space_marker.id = 0;
      free_space_marker.type = visualization_msgs::msg::Marker::POINTS;
      free_space_marker.action = visualization_msgs::msg::Marker::ADD;
      free_space_marker.scale.x = 0.05;
      free_space_marker.scale.y = 0.05;
      free_space_marker.color.r = 1.0;
      free_space_marker.color.a = 1.0;
      free_space_marker.points = free_points;
      markers.markers.push_back(free_space_marker);

      // 绿色球：自由空间中心
      visualization_msgs::msg::Marker center_marker;
      center_marker.header.frame_id = global_frame_;
      center_marker.header.stamp = node->now();
      center_marker.ns = "free_space_center";
      center_marker.id = 1;
      center_marker.type = visualization_msgs::msg::Marker::SPHERE;
      center_marker.action = visualization_msgs::msg::Marker::ADD;
      center_marker.pose.position.x = avg_x;
      center_marker.pose.position.y = avg_y;
      center_marker.pose.position.z = 0.0;
      center_marker.scale.x = 0.2;
      center_marker.scale.y = 0.2;
      center_marker.scale.z = 0.2;
      center_marker.color.g = 1.0;
      center_marker.color.a = 1.0;
      markers.markers.push_back(center_marker);

      marker_pub_->publish(markers);
    }

    return Status::SUCCEEDED;
  }

  Status BackUpTwzFree::onCycleUpdate()
  {
    // !! 获取 node 的 SharedPtr
    auto node = node_.lock();
    if (!node)
    {
      return Status::FAILED;
    }

    rclcpp::Duration time_remaining = end_time_ - node->now();
    if (time_remaining.seconds() < 0.0)
    {
      stopRobot();
      RCLCPP_WARN(node->get_logger(), "Backup time exceeded");
      return Status::FAILED;
    }

    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav2_util::getCurrentPose(
            current_pose, *tf_, global_frame_, robot_base_frame_,
            transform_tolerance_))
    {
      RCLCPP_ERROR(node->get_logger(), "Current robot pose is not available.");
      return Status::FAILED;
    }

    double diff_x = initial_pose_.pose.position.x - current_pose.pose.position.x;
    double diff_y = initial_pose_.pose.position.y - current_pose.pose.position.y;
    double distance = std::hypot(diff_x, diff_y);

    if (distance >= std::fabs(command_x_))
    {
      stopRobot();
      RCLCPP_INFO(node->get_logger(), "Backup completed successfully (distance: %.3f)", distance);
      return Status::SUCCEEDED;
    }

    auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
    cmd_vel->linear.x = twist_x_;
    cmd_vel->linear.y = twist_y_;

    geometry_msgs::msg::Pose2D pose2d;
    pose2d.x = current_pose.pose.position.x;
    pose2d.y = current_pose.pose.position.y;
    pose2d.theta = tf2::getYaw(current_pose.pose.orientation);

    if (!isCollisionFree(distance, cmd_vel.get(), pose2d))
    {
      stopRobot();
      RCLCPP_WARN(node->get_logger(), "Collision detected during backup");
      return Status::FAILED;
    }

    vel_pub_->publish(std::move(cmd_vel));
    return Status::RUNNING;
  }

} // namespace nav2_behaviors

// !! 插件导出宏（必须在 namespace 外部）
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_behaviors::BackUpTwzFree, nav2_core::Behavior)