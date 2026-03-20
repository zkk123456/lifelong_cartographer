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

#include "cartographer/io/internal/mapping_state_serialization.h"

#include "cartographer/mapping/proto/serialization.pb.h"
#include "cartographer/transform/transform.h"

namespace cartographer {
namespace io {
namespace {
using mapping::MapById;
using mapping::NodeId;
using mapping::PoseGraphInterface;
using mapping::SubmapId;
using mapping::TrajectoryNode;
using mapping::proto::SerializedData;

// 20220916 庞风麟 进行完全删除 start
mapping::proto::AllTrajectoryBuilderOptions
CreateAllTrajectoryBuilderOptionsProto(
    const std::map<int, mapping::proto::TrajectoryBuilderOptionsWithSensorIds>&
        all_options_with_sensor_ids,
    const std::vector<int>& trajectory_ids_to_serialize) {
  mapping::proto::AllTrajectoryBuilderOptions all_options_proto;
  for (auto id : trajectory_ids_to_serialize) {
    *all_options_proto.add_options_with_sensor_ids() =
        all_options_with_sensor_ids.at(id);
  }
  return all_options_proto;
}

// 20220916 庞风麟 进行完全删除 end
// Will return all trajectory ids, that have `state != DELETED`.
std::vector<int> GetValidTrajectoryIds(
    const std::map<int, PoseGraphInterface::TrajectoryState>&
        trajectory_states) {
  std::vector<int> valid_trajectories;
  for (const auto& t : trajectory_states) {
    if (t.second != PoseGraphInterface::TrajectoryState::DELETED) {
      valid_trajectories.push_back(t.first);
    }
  }
  return valid_trajectories;
}

mapping::proto::SerializationHeader CreateHeader() {
  mapping::proto::SerializationHeader header;
  header.set_format_version(kMappingStateSerializationFormatVersion);
  return header;
}

SerializedData SerializePoseGraph(const mapping::PoseGraph& pose_graph,
                                  bool include_unfinished_submaps) {
  SerializedData proto;
  // 20220916 庞风麟 彻底删除轨迹id start
  *proto.mutable_pose_graph() = pose_graph.ToProtoWithId(include_unfinished_submaps);
  // 20220916 庞风麟 彻底删除轨迹id end
  return proto;
}
// 20220916 庞风麟 彻底删除轨迹id start
SerializedData SerializeTrajectoryBuilderOptions(
    const std::map<int, mapping::proto::TrajectoryBuilderOptionsWithSensorIds>& trajectory_builder_options,
    const std::vector<int>& trajectory_ids_to_serialize,
    std::set<int> &my_unusing_trajectory) {

  SerializedData proto;
  std::map<int, mapping::proto::TrajectoryBuilderOptionsWithSensorIds> my_all_trajectory_builder_options;
  std::vector<int> my_trajectory_ids_to_serialize;
  for (const auto& entry : trajectory_builder_options) {
    if (my_unusing_trajectory.count(entry.first) == 0) {
      // LOG(ERROR) << "20220623 TrajectoryBuilderOptions is "<< entry.first;
      continue;
    }
    my_all_trajectory_builder_options.emplace(entry.first, trajectory_builder_options.at(entry.first));
    my_trajectory_ids_to_serialize.push_back(entry.first);
  }
  *proto.mutable_all_trajectory_builder_options() =
      CreateAllTrajectoryBuilderOptionsProto(my_all_trajectory_builder_options,
                                             my_trajectory_ids_to_serialize);

  return proto;
}
// 20220916 庞风麟 彻底删除轨迹id end
// 20220916 庞风麟 保存固定轨迹的数据 start
void SerializeSubmaps(
  const MapById<SubmapId, PoseGraphInterface::SubmapData>& submap_data,
  bool include_unfinished_submaps, ProtoStreamWriterInterface* const writer,
  std::set<int> &my_unusing_trajectory) {
  // Next serialize all submaps.
  for (const auto& submap_id_data : submap_data) {
    if (!include_unfinished_submaps &&
        !submap_id_data.data.submap->insertion_finished()) {
      continue;
    }
    SerializedData proto;
    auto* const submap_proto = proto.mutable_submap();
    *submap_proto = submap_id_data.data.submap->ToProto(
        /*include_probability_grid_data=*/true);
    submap_proto->mutable_submap_id()->set_trajectory_id(
        submap_id_data.id.trajectory_id);
    submap_proto->mutable_submap_id()->set_submap_index(
        submap_id_data.id.submap_index);
    writer->WriteProto(proto);
  }
}
// 20220916 庞风麟 保存固定轨迹的数据 end
// 20220916 庞风麟 保存固定轨迹的数据 start
void SerializeTrajectoryNodes(
  const MapById<NodeId, TrajectoryNode>& trajectory_nodes,
  ProtoStreamWriterInterface* const writer,
  std::set<int> &my_unusing_trajectory) {
  for (const auto& node_id_data : trajectory_nodes) {
    if (my_unusing_trajectory.count(node_id_data.id.trajectory_id) == 0) {
      // LOG(ERROR) << "20220623 node_id_data.id.trajectory_id is "<< node_id_data.id.trajectory_id;
      continue;
    }
    SerializedData proto;
    auto* const node_proto = proto.mutable_node();
    node_proto->mutable_node_id()->set_trajectory_id(
        node_id_data.id.trajectory_id);
    node_proto->mutable_node_id()->set_node_index(node_id_data.id.node_index);
    *node_proto->mutable_node_data() =
        ToProto(*node_id_data.data.constant_data);
    writer->WriteProto(proto);
  }
}
// 20220916 庞风麟 保存固定轨迹的数据 end
// 20220916 庞风麟 保存固定轨迹的数据 start
void SerializeTrajectoryData(
    const std::map<int, PoseGraphInterface::TrajectoryData>&
        all_trajectory_data,
    ProtoStreamWriterInterface* const writer,
    std::set<int> &my_unusing_trajectory) {
  for (const auto& trajectory_data : all_trajectory_data) {
    if (my_unusing_trajectory.count(trajectory_data.first) == 0) {
      // LOG(ERROR) << "20220623 trajectory_data.first is "<< trajectory_data.first;
      continue;
    }
    SerializedData proto;
    auto* const trajectory_data_proto = proto.mutable_trajectory_data();
    trajectory_data_proto->set_trajectory_id(trajectory_data.first);
    trajectory_data_proto->set_gravity_constant(
        trajectory_data.second.gravity_constant);
    *trajectory_data_proto->mutable_imu_calibration() = transform::ToProto(
        Eigen::Quaterniond(trajectory_data.second.imu_calibration[0],
                           trajectory_data.second.imu_calibration[1],
                           trajectory_data.second.imu_calibration[2],
                           trajectory_data.second.imu_calibration[3]));
    if (trajectory_data.second.fixed_frame_origin_in_map.has_value()) {
      *trajectory_data_proto->mutable_fixed_frame_origin_in_map() =
          transform::ToProto(
              trajectory_data.second.fixed_frame_origin_in_map.value());
    }
    writer->WriteProto(proto);
  }
}
// 20220916 庞风麟 保存固定轨迹的数据 end
// 20220916 庞风麟 保存固定轨迹的数据 start
void SerializeImuData(const sensor::MapByTime<sensor::ImuData>& all_imu_data,
                      ProtoStreamWriterInterface* const writer,
                      std::set<int> &my_unusing_trajectory) {
  for (const int trajectory_id : all_imu_data.trajectory_ids()) {
    if (my_unusing_trajectory.count(trajectory_id) == 0) {
      // LOG(ERROR) << "20220623 imu trajectory_id is "<< trajectory_id;
      continue;
    }
    for (const auto& imu_data : all_imu_data.trajectory(trajectory_id)) {
      SerializedData proto;
      auto* const imu_data_proto = proto.mutable_imu_data();
      imu_data_proto->set_trajectory_id(trajectory_id);
      *imu_data_proto->mutable_imu_data() = sensor::ToProto(imu_data);
      writer->WriteProto(proto);
    }
  }
}
// 20220916 庞风麟 保存固定轨迹的数据 end
// 20220916 庞风麟 保存固定轨迹的数据 start
void SerializeOdometryData(
  const sensor::MapByTime<sensor::OdometryData>& all_odometry_data,
  ProtoStreamWriterInterface* const writer,
  std::set<int> &my_unusing_trajectory) {
  for (const int trajectory_id : all_odometry_data.trajectory_ids()) {
    if (my_unusing_trajectory.count(trajectory_id) == 0) {
      // LOG(ERROR) << "20220623 odometry trajectory_id is "<< trajectory_id;
      continue;
    }
    for (const auto& odometry_data :
         all_odometry_data.trajectory(trajectory_id)) {
      SerializedData proto;
      auto* const odometry_data_proto = proto.mutable_odometry_data();
      odometry_data_proto->set_trajectory_id(trajectory_id);
      *odometry_data_proto->mutable_odometry_data() =
          sensor::ToProto(odometry_data);
      writer->WriteProto(proto);
    }
  }
}
// 20220916 庞风麟 保存固定轨迹的数据 end
// 20220916 庞风麟 保存固定轨迹的数据 start
void SerializeFixedFramePoseData(
    const sensor::MapByTime<sensor::FixedFramePoseData>&
        all_fixed_frame_pose_data,
    ProtoStreamWriterInterface* const writer,
    std::set<int> &my_unusing_trajectory) {
  for (const int trajectory_id : all_fixed_frame_pose_data.trajectory_ids()) {
    if (my_unusing_trajectory.count(trajectory_id) == 0) {
      // LOG(ERROR) << "20220623 FixedFrame trajectory_id is "<< trajectory_id;
      continue;
    }
    for (const auto& fixed_frame_pose_data :
         all_fixed_frame_pose_data.trajectory(trajectory_id)) {
      SerializedData proto;
      auto* const fixed_frame_pose_data_proto =
          proto.mutable_fixed_frame_pose_data();
      fixed_frame_pose_data_proto->set_trajectory_id(trajectory_id);
      *fixed_frame_pose_data_proto->mutable_fixed_frame_pose_data() =
          sensor::ToProto(fixed_frame_pose_data);
      writer->WriteProto(proto);
    }
  }
}
// 20220916 庞风麟 保存固定轨迹的数据 end
// 20220916 庞风麟 保存固定轨迹的数据 start
void SerializeLandmarkNodes(
    const std::map<std::string, PoseGraphInterface::LandmarkNode>&
        all_landmark_nodes,
    ProtoStreamWriterInterface* const writer,
    std::set<int> &my_unusing_trajectory) {
  for (const auto& node : all_landmark_nodes) {
    for (const auto& observation : node.second.landmark_observations) {
      if (my_unusing_trajectory.count(observation.trajectory_id) == 0) {
        // LOG(ERROR) << "20220623 Landmark trajectory_id is "<< observation.trajectory_id;
        continue;
      }
      SerializedData proto;
      auto* landmark_data_proto = proto.mutable_landmark_data();
      landmark_data_proto->set_trajectory_id(observation.trajectory_id);
      landmark_data_proto->mutable_landmark_data()->set_timestamp(
          common::ToUniversal(observation.time));
      auto* observation_proto = landmark_data_proto->mutable_landmark_data()
                                    ->add_landmark_observations();
      observation_proto->set_id(node.first);
      *observation_proto->mutable_landmark_to_tracking_transform() =
          transform::ToProto(observation.landmark_to_tracking_transform);
      observation_proto->set_translation_weight(observation.translation_weight);
      observation_proto->set_rotation_weight(observation.rotation_weight);
      writer->WriteProto(proto);
    }
  }
}
// 20220916 庞风麟 保存固定轨迹的数据 end
}  // namespace
// 20220916 庞风麟 保存固定轨迹的数据 start
void WritePbStream(
    const mapping::PoseGraph& pose_graph,
    const std::map<int, mapping::proto::TrajectoryBuilderOptionsWithSensorIds>& trajectory_builder_options,
    ProtoStreamWriterInterface* const writer, bool include_unfinished_submaps) {

  writer->WriteProto(CreateHeader());
  writer->WriteProto(SerializePoseGraph(pose_graph, include_unfinished_submaps));
  std::set<int> my_unusing_trajectory; // 记录的是使用的轨迹set集合
  for (const auto& my_submap_id_data : pose_graph.GetAllSubmapData()) {
    if (!include_unfinished_submaps && !my_submap_id_data.data.submap->insertion_finished()) {
      continue;
    }
    my_unusing_trajectory.insert(my_submap_id_data.id.trajectory_id);
  }
  // LOG(ERROR) << "20220623 my_unusing_trajectory size is " << my_unusing_trajectory.size();
  writer->WriteProto(SerializeTrajectoryBuilderOptions(
      trajectory_builder_options,
      GetValidTrajectoryIds(pose_graph.GetTrajectoryStates()), my_unusing_trajectory));
  SerializeSubmaps(pose_graph.GetAllSubmapData(), include_unfinished_submaps,
                   writer, my_unusing_trajectory);
  SerializeTrajectoryNodes(pose_graph.GetTrajectoryNodes(), writer, my_unusing_trajectory);
  SerializeTrajectoryData(pose_graph.GetTrajectoryData(), writer, my_unusing_trajectory);
  SerializeImuData(pose_graph.GetImuData(), writer, my_unusing_trajectory);
  SerializeOdometryData(pose_graph.GetOdometryData(), writer, my_unusing_trajectory);
  SerializeFixedFramePoseData(pose_graph.GetFixedFramePoseData(), writer, my_unusing_trajectory);
  SerializeLandmarkNodes(pose_graph.GetLandmarkNodes(), writer, my_unusing_trajectory);
  // LOG(ERROR) << "202200916 pfl all data have added to pbstream.";
}
// 20220916 庞风麟 保存固定轨迹的数据 end
}  // namespace io
}  // namespace cartographer
