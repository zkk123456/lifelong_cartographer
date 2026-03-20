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

POSE_GRAPH = {
  optimize_every_n_nodes = 20,--多少节点进行一次优化，0为关闭后端优化。
--constraint_builder为约束项参数
--非全局约束（intra submaps constraints）：一条轨迹上的不同节点约束。
--全局约束（inter submaps constraints或者loop closure constrains）：新子图与先前的足够近（search window）的节点之间的约束。
  constraint_builder = {
    sampling_ratio = 0.3,--约束采样，太多则速度慢，太少则会导致约束丢失，闭环效果不好
    max_constraint_distance = 15.,--最大约束距离
    min_score = 0.45,--Fast csm的最低分数，高于此分数才进行优化。
    global_localization_min_score = 0.3,--全局定位最小分数，低于此分数则全局定位不可靠。
    loop_closure_translation_weight = 1.1e4,--闭环平移约束权重
    loop_closure_rotation_weight = 1e5,--闭环旋转约束权重
    log_matches = false,--除了rviz中的约束显示，还可以打开直方图约束，直方图的约束构建器是否开启
 fast_correlative_scan_matcher = {--fast csm的搜索窗口参数
      linear_search_window = 5.,
      angular_search_window = math.rad(30.),
      branch_and_bound_depth = 7,--分支定界的最深节点，深度优先搜索
    },
    ceres_scan_matcher = {--ceres优化器的参数，可以参考前端
      occupied_space_weight = 20.,
      translation_weight = 10.,
      rotation_weight = 1.,
      ceres_solver_options = {
        use_nonmonotonic_steps = true,
        max_num_iterations = 10,
        num_threads = 1,
      },
    },
    fast_correlative_scan_matcher_3d = {--3d fast csm参数配置
      branch_and_bound_depth = 8,
      full_resolution_depth = 3,
      min_rotational_score = 0.77,
      min_low_resolution_score = 0.55,
      linear_xy_search_window = 5.,
      linear_z_search_window = 1.,
      angular_search_window = math.rad(15.),
    },
    ceres_scan_matcher_3d = {--3d ceres优化器配置
      occupied_space_weight_0 = 5.,
      occupied_space_weight_1 = 30.,
      translation_weight = 10.,
      rotation_weight = 1.,
      only_optimize_yaw = false,
      ceres_solver_options = {
        use_nonmonotonic_steps = false,
        max_num_iterations = 10,
        num_threads = 1,
      },
    },
  },
  matcher_translation_weight = 5e2,--匹配的平移权重（这个是非全局的约束，区别于上面的全局约束）
  matcher_rotation_weight = 1.6e3,--匹配的旋转权重
  --残差方程的参数配置
  optimization_problem = {
    huber_scale = 1e1,--huber损失函数，数值越大，离群值（异常值）影响越大
    acceleration_weight = 1.1e2,--imu的加速度权重
    rotation_weight = 1.6e4,--imu的旋转权重
    local_slam_pose_translation_weight = 1e5,--局部匹配的平移权重（局部匹配的粗略估计）
    local_slam_pose_rotation_weight = 1e5,--局部匹配的旋转权重
    odometry_translation_weight = 1e3,--odom的平移权重
    odometry_rotation_weight = 1.7e3,--odom的旋转权重
    fixed_frame_pose_translation_weight = 1e1,--固定帧的平移权重（类似于gps），以下都是固定帧，目前我们还没有用全局定位的传感器
    fixed_frame_pose_rotation_weight = 1e2,
    fixed_frame_pose_use_tolerant_loss = false,
    fixed_frame_pose_tolerant_loss_param_a = 1,
    fixed_frame_pose_tolerant_loss_param_b = 1,
    log_solver_summary = false,
    use_online_imu_extrinsics_in_3d = true,
    fix_z_in_3d = false,
    ceres_solver_options = {--可以参考前端
      use_nonmonotonic_steps = false,
      max_num_iterations = 50,
      num_threads = 7,
    },
  },
  max_num_final_iterations = 200,--结束建图之后的优化迭代次数
  global_sampling_ratio = 0.003,--全局定位时使用，生成单个定位速率
  log_residual_histograms = true,--记录残差直方图
  global_constraint_search_after_n_seconds = 0.5,
  --  overlapping_submaps_trimmer_2d = {
  --    fresh_submaps_count = 1,
  --    min_covered_area = 2,
  --    min_added_submaps_count = 5,
  --  },
}
