// MIT License

// Copyright (c) 2026 Saurabh Gupta

// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:

// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.

// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
#include "retro_slam.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <optional>
#include <span>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

#include "RetroSlamConfig.h"
#include "submap_graph.hpp"
#include "voxel_map.hpp"

namespace {
std::vector<Eigen::Vector3d> ComputeLocalmapTrajectory(
    const std::span<const retro_slam::Submap> &submaps) {
    const size_t num_poses =
        std::transform_reduce(submaps.begin(), submaps.end(), size_t{0}, std::plus<>(),
                              [](const auto &submap) { return submap.traj_.size(); });
    std::vector<Eigen::Vector3d> localmap_trajectory;
    localmap_trajectory.reserve(num_poses);
    for (const auto &submap : submaps) {
        const auto &keypose = submap.keypose_;
        for (const auto &pose : submap.traj_) {
            localmap_trajectory.emplace_back(keypose * pose.translation());
        }
    }
    return localmap_trajectory;
}

double ComputeHausdorffDistance(const std::vector<Eigen::Vector3d> &source_positions,
                                const std::vector<Eigen::Vector3d> &target_positions,
                                const double max_distance_threshold) {
    double max_distance_threshold_sq = max_distance_threshold * max_distance_threshold;
    double max_distance = 0.0;

    // Check distance from source to target
    for (const auto &src_position : source_positions) {
        double min_distance = std::numeric_limits<double>::max();
        for (const auto &tgt_position : target_positions) {
            min_distance = std::min(min_distance, (src_position - tgt_position).squaredNorm());
        }
        if (min_distance > max_distance_threshold_sq) {
            return std::numeric_limits<double>::max();
        }
        max_distance = std::max(max_distance, min_distance);
    }

    // Check distance from target to source
    for (const auto &tgt_position : target_positions) {
        double min_distance = std::numeric_limits<double>::max();
        for (const auto &src_position : source_positions) {
            min_distance = std::min(min_distance, (src_position - tgt_position).squaredNorm());
        }
        if (min_distance > max_distance_threshold_sq) {
            return std::numeric_limits<double>::max();
        }
        max_distance = std::max(max_distance, min_distance);
    }
    return std::sqrt(max_distance);
}
}  // namespace

using retro_slam::Submap;

namespace retro_slam {
RetroSLAM::RetroSLAM(const RetroSlamConfig &config)
    : config_(config),
      hausdorff_distance_threshold_(config.odometry.max_range),
      odometry_pipeline_(config.odometry),
      submap_graph_(config.odometry),
      closer_(config.loop_closer),
      optimizer_(config.pose_graph_optimizer.max_iterations, config.pose_graph_optimizer.verbose),
      submap_voxel_grid_(config.local_mapper.submap_voxel_size),
      local_map_voxel_grid_(config.local_mapper.localmap_voxel_size) {
    optimizer_.AddVariable(0, Eigen::Isometry3d::Identity());
    optimizer_.FixVariable(0);
}

void RetroSLAM::ProcessScan(const std::vector<Eigen::Vector3d> &scan_points,
                            const std::vector<double> &scan_timestamps) {
    auto [deskewed_frame, _] = odometry_pipeline_.RegisterFrame(scan_points, scan_timestamps);
    const Eigen::Matrix<double, 6, 6> &hessian = odometry_pipeline_.hessian();
    const Eigen::Isometry3d scan_to_odom_pose(odometry_pipeline_.pose().matrix());

    slam_state_.localmap_T_scan = slam_state_.odom_T_localmap.inverse() * scan_to_odom_pose;
    local_map_voxel_grid_.IntegrateFrame(deskewed_frame, slam_state_.localmap_T_scan);

    slam_state_.submap_T_scan = slam_state_.odom_T_submap.inverse() * scan_to_odom_pose;
    submap_voxel_grid_.IntegrateFrame(deskewed_frame, slam_state_.submap_T_scan);

    local_trajectory_.emplace_back(slam_state_.submap_T_scan);
    hessians_.emplace_back(hessian);

    latest_scan_points_ = std::move(deskewed_frame);
    latest_scan_pose_ = submap_graph_.CurrentKeypose() * slam_state_.submap_T_scan;

    const bool split_local_map = slam_state_.localmap_T_scan.translation().norm() >
                                 config_.local_mapper.localmap_splitting_distance;
    const bool split_submap = slam_state_.submap_T_scan.translation().norm() >
                              config_.local_mapper.submap_splitting_distance;
    if (split_submap || split_local_map) {
        FinalizeSubmap(local_trajectory_, hessians_, submap_voxel_grid_.Pointcloud());
        ResetSubmapState();
        slam_state_.odom_T_submap = scan_to_odom_pose;
    }
    if (split_local_map) {
        const auto &[pointcloud, voxel_means, voxel_normals] = GenerateLocalMapSplit();
        ComputeClosures(pointcloud, voxel_means, voxel_normals);
        ResetLocalMapState();
        slam_state_.odom_T_localmap = scan_to_odom_pose;
    }
}

void RetroSLAM::Exit() {
    if (local_trajectory_.size() > 1) {
        FinalizeSubmap(local_trajectory_, hessians_, submap_voxel_grid_.Pointcloud());
        const auto &[pointcloud, voxel_means, voxel_normals] = GenerateLocalMapSplit();
        ComputeClosures(pointcloud, voxel_means, voxel_normals);
    }
}

void RetroSLAM::FinalizeSubmap(const std::vector<Eigen::Isometry3d> &trajectory,
                               const std::vector<Eigen::Matrix<double, 6, 6>> &hessians,
                               const std::vector<Eigen::Vector3d> &pointcloud) {
    submap_ids_in_local_map_.emplace_back(submap_graph_.CurrentSubmapId());
    const Eigen::Isometry3d current_keypose = submap_graph_.CurrentKeypose();
    for (size_t id = 1; id < trajectory.size(); ++id) {
        const int current_scan_id = static_cast<int>(submap_graph_.CurrentSubmap().scan_id_ + id);
        const Eigen::Isometry3d &previous_local_pose = trajectory[id - 1];
        const Eigen::Isometry3d &current_local_pose = trajectory[id];
        optimizer_.AddVariable(current_scan_id, current_keypose * current_local_pose);
        optimizer_.AddFactor(current_scan_id, current_scan_id - 1,
                             previous_local_pose.inverse() * current_local_pose, hessians[id]);
    }
    submap_graph_.FinalizeSubmap(trajectory, pointcloud);
    ++graph_version_;
}

void RetroSLAM::ResetSubmapState() {
    const auto retained_points = submap_voxel_grid_.PointsWithinRadiusFromLocation(
        slam_state_.submap_T_scan.translation(), config_.odometry.max_range);
    submap_voxel_grid_.Clear();
    submap_voxel_grid_.IntegrateFrame(retained_points, slam_state_.submap_T_scan.inverse());
    local_trajectory_.erase(local_trajectory_.begin() + 1, local_trajectory_.end());
    hessians_.erase(hessians_.begin() + 1, hessians_.end());
}

std::tuple<std::vector<Eigen::Vector3d>, std::vector<Eigen::Vector3d>, std::vector<Eigen::Vector3d>>
RetroSLAM::GenerateLocalMapSplit() {
    auto pointcloud = local_map_voxel_grid_.Pointcloud();
    auto [voxel_means, voxel_normals] = local_map_voxel_grid_.PerVoxelMeanAndNormal();
    return {std::move(pointcloud), std::move(voxel_means), std::move(voxel_normals)};
}

void RetroSLAM::ResetLocalMapState() {
    const auto retained_points = local_map_voxel_grid_.PointsWithinRadiusFromLocation(
        slam_state_.localmap_T_scan.translation(), config_.odometry.max_range);
    local_map_voxel_grid_.Clear();
    local_map_voxel_grid_.IntegrateFrame(retained_points, slam_state_.localmap_T_scan.inverse());
}

bool RetroSLAM::ComputeClosures(const std::vector<Eigen::Vector3d> &query_points,
                                const std::vector<Eigen::Vector3d> &voxel_means,
                                const std::vector<Eigen::Vector3d> &voxel_normals) {
    slam_state_.submaps_per_localmap.emplace_back(submap_ids_in_local_map_);
    submap_ids_in_local_map_.clear();
    const auto loop_closure_result = closer_.Compute(query_points, voxel_means, voxel_normals);
    if (loop_closure_result.success) {
        const auto src_submaps = LocalMapSubmaps(loop_closure_result.ref_id);
        const auto tgt_submaps = LocalMapSubmaps(loop_closure_result.query_id);

        const Eigen::Isometry3d rel_pose_constraint = tgt_submaps[0].keypose_ *
                                                      loop_closure_result.pose_constraint *
                                                      src_submaps[0].keypose_.inverse();
        const auto candidates =
            FindSubmapClosureCandidates(src_submaps, tgt_submaps, rel_pose_constraint);

        const bool closure_inserted = RegisterSubmapClosures(candidates);
        if (closure_inserted) {
            OptimizePoseGraph();
            if (slam_state_.last_closure_query_id != -1) {
                ComputeGraphTraversalConstraints(loop_closure_result.query_id,
                                                 loop_closure_result.ref_id);
            }
            slam_state_.last_closure_query_id = loop_closure_result.query_id;
            slam_state_.last_closure_ref_id = loop_closure_result.ref_id;
        }
        return closure_inserted;
    }
    return false;
}

void RetroSLAM::ComputeGraphTraversalConstraints(const int current_localmap_query_id,
                                                 const int current_localmap_ref_id) {
    const double max_range = config_.odometry.max_range;
    const double max_keypose_distance_sq = 4.0 * max_range * max_range;
    const int src_begin = std::min(current_localmap_ref_id, slam_state_.last_closure_ref_id) + 1;
    const int src_end = std::max(current_localmap_ref_id, slam_state_.last_closure_ref_id);
    if (src_begin >= src_end) return;

    bool closure_inserted = false;
    for (int tgt_localmap_id = slam_state_.last_closure_query_id + 1;
         tgt_localmap_id < current_localmap_query_id; ++tgt_localmap_id) {
        const auto tgt_submaps = LocalMapSubmaps(tgt_localmap_id);

        const auto target_localmap_trajectory = ComputeLocalmapTrajectory(tgt_submaps);
        for (int src_localmap_id = src_begin; src_localmap_id < src_end; ++src_localmap_id) {
            const auto src_submaps = LocalMapSubmaps(src_localmap_id);
            if ((tgt_submaps[0].keypose_.translation() - src_submaps[0].keypose_.translation())
                    .squaredNorm() > max_keypose_distance_sq) {
                continue;
            }

            const auto source_localmap_trajectory = ComputeLocalmapTrajectory(src_submaps);
            const double hausdorff_distance = ComputeHausdorffDistance(
                source_localmap_trajectory, target_localmap_trajectory, max_range);
            if (hausdorff_distance <= max_range) {
                const auto candidates = FindSubmapClosureCandidates(src_submaps, tgt_submaps,
                                                                    Eigen::Isometry3d::Identity());
                closure_inserted = RegisterSubmapClosures(candidates) || closure_inserted;
            }
        }
    }
    if (closure_inserted) OptimizePoseGraph();
}

std::vector<SubmapClosureCandidate> RetroSLAM::FindSubmapClosureCandidates(
    const std::span<const Submap> &src_submaps,
    const std::span<const Submap> &tgt_submaps,
    const Eigen::Isometry3d &rel_pose_constraint) {
    auto positions_in = [](const Eigen::Isometry3d &submap_keypose, const Submap &submap) {
        std::vector<Eigen::Vector3d> positions;
        positions.reserve(submap.traj_.size());
        for (const auto &pose : submap.traj_) {
            positions.emplace_back(submap_keypose * pose.translation());
        }
        return positions;
    };

    std::vector<std::vector<Eigen::Vector3d>> tgt_positions;
    tgt_positions.reserve(tgt_submaps.size());
    for (const auto &tgt_submap : tgt_submaps) {
        tgt_positions.emplace_back(positions_in(tgt_submap.keypose_, tgt_submap));
    }

    std::vector<SubmapClosureCandidate> candidates;
    candidates.reserve(src_submaps.size());
    for (const Submap &src_submap : src_submaps) {
        const auto src_positions =
            positions_in(rel_pose_constraint * src_submap.keypose_, src_submap);

        double lowest_hausdorff_distance = hausdorff_distance_threshold_;
        std::optional<size_t> best_tgt_idx = std::nullopt;
        for (size_t idx = 0; idx < tgt_submaps.size(); ++idx) {
            const double hausdorff_distance = ComputeHausdorffDistance(
                src_positions, tgt_positions[idx], hausdorff_distance_threshold_);
            if (hausdorff_distance <= lowest_hausdorff_distance) {
                lowest_hausdorff_distance = hausdorff_distance;
                best_tgt_idx = idx;
            }
        }
        if (best_tgt_idx) {
            const Submap &matched = tgt_submaps[*best_tgt_idx];
            const Eigen::Isometry3d initial_guess =
                matched.keypose_.inverse() * rel_pose_constraint * src_submap.keypose_;
            candidates.emplace_back(src_submap.submap_id_, matched.submap_id_, src_submap.scan_id_,
                                    matched.scan_id_, initial_guess);
        }
    }
    return candidates;
}

bool RetroSLAM::RegisterSubmapClosures(const std::vector<SubmapClosureCandidate> &candidates) {
    if (candidates.empty()) return false;
    bool closure_inserted = false;
    for (const auto &candidate : candidates) {
        const auto registration_result = submap_graph_.RegisterSubmaps(
            candidate.src_id, candidate.tgt_id, candidate.initial_guess);
        if (registration_result.fitness_score > config_.loop_closer.fitness_threshold) {
            closure_inserted = true;
            loop_closures_.emplace_back(candidate.src_id, candidate.tgt_id);
            optimizer_.AddFactor(candidate.src_scan_id, candidate.tgt_scan_id,
                                 registration_result.refined_pose, registration_result.hessian);
        }
    }
    return closure_inserted;
}

void RetroSLAM::OptimizePoseGraph() {
    optimizer_.Optimize();
    const auto &estimates = optimizer_.Estimates();
    submap_graph_.UpdateFromPoseGraphEstimates(estimates);
    ++graph_version_;
}

std::vector<Eigen::Isometry3d> RetroSLAM::LocalMapKeyposes() const {
    const auto submap_keyposes = submap_graph_.Keyposes();
    std::vector<Eigen::Isometry3d> local_map_keyposes;
    local_map_keyposes.reserve(slam_state_.submaps_per_localmap.size());
    for (const auto &submap_ids : slam_state_.submaps_per_localmap) {
        local_map_keyposes.emplace_back(submap_keyposes[submap_ids[0]]);
    }
    return local_map_keyposes;
}

std::vector<Eigen::Vector3d> RetroSLAM::GenerateGlobalMap() const {
    retro_slam::VoxelMap global_map(config_.local_mapper.submap_voxel_size);
    for (const auto &submap : this->Submaps()) {
        if (!submap.pcd_.empty()) {
            global_map.IntegrateFrame(submap.pcd_, submap.keypose_);
        }
    }
    return global_map.Pointcloud();
}

void RetroSLAM::DumpMetadata(const std::string &results_dir) const {
    closer_.DumpMetadata(results_dir);
    optimizer_.WriteGraph(results_dir + "/pose_graph.g2o");
    const auto global_map_points = GenerateGlobalMap();
    VoxelMap::SaveAsPLY(results_dir + "/global_map.ply", global_map_points);
}
}  // namespace retro_slam
