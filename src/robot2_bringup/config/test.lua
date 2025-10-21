-- Copyright 2016 The Cartographer Authors
--
-- Licensed under the Apache License, Version 2.0 (the "License");
-- you may not use this file except in compliance with the License.
-- You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
-- Unless required by applicable law or agreed to in writing, software
-- distributed under the License is distributed on an "AS IS" BASIS,
-- WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
-- See the License for the specific language governing permissions and
-- limitations under the License.

-- 加载Cartographer官方的基础配置文件结构
include "map_builder.lua"
include "trajectory_builder.lua"

-- ===============================================================================
-- 全局选项 (OPTIONS)
-- ===============================================================================
options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "base_link",
  odom_frame = "odom",
  provide_odom_frame = true,
  publish_frame_projected_to_2d = true,
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
}

-- ===============================================================================
-- 地图构建器 (MAP_BUILDER)
-- 通常保持默认即可
-- ===============================================================================
MAP_BUILDER.use_trajectory_builder_2d = true

-- ===============================================================================
-- 轨迹构建器 (TRAJECTORY_BUILDER)
-- 这是最关键的、结构必须正确的部分
-- ===============================================================================

--
-- 1. 顶层 TRAJECTORY_BUILDER 参数 (例如采样率)
--
TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}
TRAJECTORY_BUILDER.rangefinder_sampling_ratio = 1.
TRAJECTORY_BUILDER.odometry_sampling_ratio = 1.
TRAJECTORY_BUILDER.fixed_frame_pose_sampling_ratio = 1.
TRAJECTORY_BUILDER.imu_sampling_ratio = 1.
TRAJECTORY_BUILDER.landmarks_sampling_ratio = 1.

--
-- 2. 2D专用的子表 TRAJECTORY_BUILDER.trajectory_builder_2d
--
TRAJECTORY_BUILDER.trajectory_builder_2d.use_imu_data = true
-- !! 注意 !!: 请根据您的激光雷达实际有效范围修改下面两个参数
TRAJECTORY_BUILDER.trajectory_builder_2d.min_range = 0.1
TRAJECTORY_BUILDER.trajectory_builder_2d.max_range = 30.0
TRAJECTORY_BUILDER.trajectory_builder_2d.missing_data_ray_length = 5.0

-- Ceres扫描匹配器权重: 提高对IMU的信任度
TRAJECTORY_BUILDER.trajectory_builder_2d.ceres_scan_matcher.translation_weight = 1e2
TRAJECTORY_BUILDER.trajectory_builder_2d.ceres_scan_matcher.rotation_weight = 1e3 -- 大幅提高旋转权重

-- ===============================================================================
-- 位姿图 (POSE_GRAPH) - 全局SLAM
-- 目标: 变得极其“挑剔”，杜绝跳变
-- ===============================================================================
POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.constraint_builder.max_constraint_distance = 15.
POSE_GRAPH.constraint_builder.min_score = 0.68 -- 大幅提高闭环分数门槛
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.73

POSE_GRAPH.matcher_translation_weight = 5e2
POSE_GRAPH.matcher_rotation_weight = 1.6e3

POSE_GRAPH.optimization_problem = {
  huber_scale = 1e1,
  acceleration_weight = 1e3,
  rotation_weight = 3e3,
  use_online_imu_extrinsics = true,
  imu_acceleration_weight = 1e2,
  imu_rotation_weight = 2e2,
  consecutive_node_translation_weight = 1e5,
  consecutive_node_rotation_weight = 1e5,
  log_solver_summary = true,
}

return options