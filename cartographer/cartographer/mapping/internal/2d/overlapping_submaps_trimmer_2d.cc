/*
 * Copyright 2018 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cartographer/mapping/internal/2d/overlapping_submaps_trimmer_2d.h"

#include <algorithm>

#include "cartographer/mapping/2d/submap_2d.h"

namespace cartographer {
namespace mapping {
namespace {

class SubmapCoverageGrid2D {
 public:
  // Aliases for documentation only (no type-safety).
  using CellId = std::pair<int64 /* x cells */, int64 /* y cells */>;
  using StoredType = std::vector<std::pair<SubmapId, int8>>;

  SubmapCoverageGrid2D(const MapLimits& map_limits)
      : offset_(map_limits.max()), resolution_(map_limits.resolution()) {}

  void AddPoint(const Eigen::Vector2d& point, const SubmapId& submap_id,
                const int8& time) {
    CellId cell_id{common::RoundToInt64((offset_(0) - point(0)) / resolution_),
                   common::RoundToInt64((offset_(1) - point(1)) / resolution_)};
    cells_[cell_id].emplace_back(submap_id, time);
  }

  const std::map<CellId, StoredType>& cells() const { return cells_; }
  double resolution() const { return resolution_; }

 private:
  Eigen::Vector2d offset_;
  double resolution_;
  std::map<CellId, StoredType> cells_;
};

// Iterates over every cell in a submap, transforms the center of the cell to
// the global frame and then adds the submap id and the timestamp of the most
// recent range data insertion into the global grid.
// 遍历子地图中的每个单元格，将单元格的中心转换为全局框架，然后将子地图id和最近范围数据插入的时间戳添加到全局网格中。
std::set<SubmapId> AddSubmapsToSubmapCoverageGrid2D(
    const std::map<SubmapId, int8>& submap_freshness,
    const MapById<SubmapId, PoseGraphInterface::SubmapData>& submap_data,
    SubmapCoverageGrid2D* coverage_grid) {
  std::set<SubmapId> all_submap_ids;

  //遍历所有的submap
  for (const auto& submap : submap_data) {
    auto freshness = submap_freshness.find(submap.id);
    // 20220916 庞风麟 添加打印消息 start
    if (freshness == submap_freshness.end()) {
      continue;
    }
    // 20220916 庞风麟 添加打印消息 end
    if (!submap.data.submap->insertion_finished()) continue;
    //freshness submap 和 finish submap 进行下面操作
    all_submap_ids.insert(submap.id);
    const Grid2D& grid =
        *std::static_pointer_cast<const Submap2D>(submap.data.submap)->grid();
    // Iterate over every cell in a submap.
    Eigen::Array2i offset;
    CellLimits cell_limits;
    grid.ComputeCroppedLimits(&offset, &cell_limits);
    if (cell_limits.num_x_cells == 0 || cell_limits.num_y_cells == 0) {
      LOG(WARNING) << "Empty grid found in submap ID = " << submap.id;
      continue;
    }

    const transform::Rigid3d& global_frame_from_submap_frame = submap.data.pose;  //PoseGraphInterface::SubmapData 的 pose
    const transform::Rigid3d submap_frame_from_local_frame =
        submap.data.submap->local_pose().inverse();   ////PoseGraphInterface::SubmapData 的 pose
    //遍历每个submap的cell
    for (const Eigen::Array2i& xy_index : XYIndexRangeIterator(cell_limits)) {
      const Eigen::Array2i index = xy_index + offset;
      if (!grid.IsKnown(index)) continue;

      const transform::Rigid3d center_of_cell_in_local_frame =
          transform::Rigid3d::Translation(Eigen::Vector3d(
              grid.limits().max().x() -
                  grid.limits().resolution() * (index.y() + 0.5),
              grid.limits().max().y() -
                  grid.limits().resolution() * (index.x() + 0.5),
              0));

      const transform::Rigid2d center_of_cell_in_global_frame =
          transform::Project2D(global_frame_from_submap_frame *
                               submap_frame_from_local_frame *
                               center_of_cell_in_local_frame);
      coverage_grid->AddPoint(center_of_cell_in_global_frame.translation(),
                              submap.id, freshness->second);
    }
  }
  return all_submap_ids;
}

// Uses intra-submap constraints and trajectory node timestamps to identify time
// of the last range data insertion to the submap.    使用子映射内部约束和轨迹节点时间戳来标识最后一次向子映射插入范围数据的时间。
std::map<SubmapId, int8> ComputeSubmapFreshness(
    const MapById<SubmapId, PoseGraphInterface::SubmapData>& submap_data,
    const MapById<NodeId, TrajectoryNode>& trajectory_nodes,
    const std::vector<PoseGraphInterface::Constraint>& constraints) {
  std::map<SubmapId, int8> submap_freshness;  //此处存的是：SubmapId,trajectory_id

  // Find the node with the largest NodeId per SubmapId.
  // 20220916 庞风麟 不使用约束得到每个子图的最大node_id start
  std::map<SubmapId, int8> submap_to_latest_node;
  for (const auto& submap : submap_data) {
    auto submap_to_node = submap_to_latest_node.find(submap.id);
    if (submap_to_node == submap_to_latest_node.end()) {
      submap_to_latest_node.insert(
          std::make_pair(submap.id, (int8)submap.id.trajectory_id));
      continue;
    }
  }

  // Find timestamp of every latest node.
  for (const auto& submap_id_to_node_id : submap_to_latest_node) {
    auto submap_data_item = submap_data.find(submap_id_to_node_id.first);
    if (submap_data_item == submap_data.end()) {
      LOG(WARNING) << "Intra-submap constraint between SubmapID = "
                   << submap_id_to_node_id.first << " and NodeID "
                   << submap_id_to_node_id.second << " is missing submap data";
      continue;
    }
    submap_freshness[submap_data_item->id] = submap_id_to_node_id.second;
  }
  return submap_freshness;
}

// Returns IDs of submaps that have less than 'min_covered_cells_count' cells
// not overlapped by at least 'fresh_submaps_count' submaps.  返回单元数小于'min_covered_cells_count'且不与'fresh_submaps_count'子映射重叠的子映射的id。
std::vector<SubmapId> FindSubmapIdsToTrim(
    const SubmapCoverageGrid2D& coverage_grid,
    const std::set<SubmapId>& all_submap_ids, uint16 fresh_submaps_count,
    uint16 min_covered_cells_count) {
  std::map<SubmapId, uint16> submap_to_covered_cells_count;
  for (const auto& cell : coverage_grid.cells()) 
  {
    //1）找出cell上对应的所有submaps,如果submaps个数大于fresh_submap_count则取出最新的fresh_submap_count个submaps, 
    //std::sort()是自定义的按照submap_id降序的排序函数。
    std::vector<std::pair<SubmapId, int8>> submaps_per_cell(cell.second);

    // In case there are several submaps covering the cell, only the freshest
    // submaps are kept.
    if (submaps_per_cell.size() > fresh_submaps_count) {
      // Sort by time in descending order.
      std::sort(submaps_per_cell.begin(), submaps_per_cell.end(),
                [](const std::pair<SubmapId, int8>& left,
                   const std::pair<SubmapId, int8>& right) {
                  return left.second > right.second;
                });
      submaps_per_cell.erase(submaps_per_cell.begin() + fresh_submaps_count,
                             submaps_per_cell.end());
    }
    //统计某个cell对应的submaps上其他的cells的个数
    for (const std::pair<SubmapId, int8>& submap : submaps_per_cell) {
      ++submap_to_covered_cells_count[submap.first];
    }
  }
  std::vector<SubmapId> submap_ids_to_keep;
  // 20220916 庞风麟 不能删除轨迹0 start
  // 先找到最大的轨迹id
  int my_max = 0;
  for (const auto& id : all_submap_ids) {
    my_max = std::max(my_max, id.trajectory_id);
  }
  // LOG(ERROR) << "20220630 pfl my_max is " << my_max;
  //从参与submap_to_covered_cells_count的submaps中选出需要keep下来的
  for (const auto& id_to_cells_count : submap_to_covered_cells_count) {
    // 0表示删除的轨迹不能是0，必须保存0 经过测试，还是要保留最新的一个
    if (id_to_cells_count.second < min_covered_cells_count &&
        id_to_cells_count.first.trajectory_id != 0 && 
        id_to_cells_count.first.trajectory_id != my_max) {
      continue;
    }
    submap_ids_to_keep.push_back(id_to_cells_count.first);
  }
  // 20220916 庞风麟 不能删除轨迹0 end

//C++函数 std::is_sorted 检查范围 [first, last] 中的元素是否按升序排列。元素使用 ** < ** 操作符进行比较。
//true: 如果元素按非递减顺序排序。
//false: 任何按递减顺序排列的元素。
  DCHECK(std::is_sorted(submap_ids_to_keep.begin(), submap_ids_to_keep.end()));
  std::vector<SubmapId> result;
  std::set_difference(all_submap_ids.begin(), all_submap_ids.end(),
                      submap_ids_to_keep.begin(), submap_ids_to_keep.end(),
                      std::back_inserter(result));
  return result;
}

}  // namespace

void OverlappingSubmapsTrimmer2D::Trim(Trimmable* pose_graph) 
{
   //0. 从pose graph中获取已经finished的submap data
  const auto submap_data = pose_graph->GetOptimizedSubmapData();
  //min_added_submaps_count = 5 代表在5个submaps之后才会进行该项操作，这个参数不实用，主要是上面两个
  if (submap_data.size() - current_submap_count_ <= min_added_submaps_count_) {
    return;
  }
  //1.获取submap的范围
  const MapLimits first_submap_map_limits =
      std::static_pointer_cast<const Submap2D>(submap_data.begin()->data.submap)
          ->grid()
          ->limits();
  //2.转化为CoverageGrid,用来做覆盖检测
  SubmapCoverageGrid2D coverage_grid(first_submap_map_limits);
  //3.在pose_graph中找出约束为INTRA_SUBMAP每个submap中最晚插入node的时间
  //const std::map<SubmapId, int8> submap_freshness ,此处保存的是：SubmapId,trajectory_id
  const std::map<SubmapId, int8> submap_freshness =
      ComputeSubmapFreshness(submap_data, pose_graph->GetTrajectoryNodes(),
                             pose_graph->GetConstraints());
  //4.构造submaps的coverage grid
  const std::set<SubmapId> all_submap_ids = AddSubmapsToSubmapCoverageGrid2D(
      submap_freshness, submap_data, &coverage_grid);
  //5.根据最小覆盖区域面积找到需要trim掉的submap_ids_to_remove
  const std::vector<SubmapId> submap_ids_to_remove = FindSubmapIdsToTrim(
      coverage_grid, all_submap_ids, fresh_submaps_count_,
      min_covered_area_ / common::Pow2(coverage_grid.resolution()));

  current_submap_count_ = submap_data.size() - submap_ids_to_remove.size();
  for (const SubmapId& id : submap_ids_to_remove) {
    pose_graph->TrimSubmap(id);
  }
}

}  // namespace mapping
}  // namespace cartographer
