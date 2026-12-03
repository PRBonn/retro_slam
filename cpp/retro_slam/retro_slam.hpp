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
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <span>
#include <string>
#include <tuple>
#include <vector>

#include "RetroSlamConfig.h"
#include "kiss_icp/pipeline/KissICP.hpp"
#include "loop_closer.hpp"
#include "pose_graph_optimizer.hpp"
#include "submap_graph.hpp"
#include "voxel_map.hpp"

namespace retro_slam {
struct SubmapClosureCandidate {
    int src_id;
    int tgt_id;
    int src_scan_id;
    int tgt_scan_id;
    Eigen::Isometry3d initial_guess;

    SubmapClosureCandidate(const int src_id,
                           const int tgt_id,
                           const int src_scan_id,
                           const int tgt_scan_id,
                           const Eigen::Isometry3d &initial_guess)
        : src_id(src_id),
          tgt_id(tgt_id),
          src_scan_id(src_scan_id),
          tgt_scan_id(tgt_scan_id),
          initial_guess(initial_guess) {}
};

struct SlamState {
    int last_closure_query_id = -1;
    int last_closure_ref_id = -1;
    Eigen::Isometry3d odom_T_localmap = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d localmap_T_scan = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d odom_T_submap = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d submap_T_scan = Eigen::Isometry3d::Identity();
    std::vector<std::vector<size_t>> submaps_per_localmap;
};

struct LoopClosure {
    int ref_scan_id;
    int query_scan_id;
    LoopClosure(const int ref_id, const int query_id)
        : ref_scan_id(ref_id), query_scan_id(query_id) {}
};

class RetroSLAM {
public:
    explicit RetroSLAM(const RetroSlamConfig &config);

    void ProcessScan(const std::vector<Eigen::Vector3d> &scan_points,
                     const std::vector<double> &scan_timestamps);
    void Exit();
    void DumpMetadata(const std::string &results_dir) const;

    // Back-end entry points for front-ends that do their own local mapping (the ROS node).
    void FinalizeSubmap(const std::vector<Eigen::Isometry3d> &trajectory,
                        const std::vector<Eigen::Matrix<double, 6, 6>> &hessians,
                        const std::vector<Eigen::Vector3d> &pointcloud);
    bool ComputeClosures(const std::vector<Eigen::Vector3d> &query_points,
                         const std::vector<Eigen::Vector3d> &voxel_means,
                         const std::vector<Eigen::Vector3d> &voxel_normals);

    // Graph state
    std::uint64_t GraphVersion() const { return graph_version_; }
    std::vector<Eigen::Isometry3d> Poses() const { return optimizer_.Estimates(); }
    std::vector<Eigen::Isometry3d> SubmapKeyposes() const { return submap_graph_.Keyposes(); }
    std::vector<Eigen::Isometry3d> LocalMapKeyposes() const;
    std::span<const Submap> Submaps() const { return submap_graph_.Submaps(); }
    const std::vector<LoopClosure> &LoopClosures() const { return loop_closures_; }

    Eigen::Isometry3d CurrentKeypose() const { return submap_graph_.CurrentKeypose(); }
    const std::vector<Eigen::Isometry3d> &LocalTrajectory() const { return local_trajectory_; }
    const std::vector<Eigen::Vector3d> &LatestScanPoints() const { return latest_scan_points_; }
    const Eigen::Isometry3d &LatestScanPose() const { return latest_scan_pose_; }
    std::vector<Eigen::Vector3d> GlobalMapPoints() const { return GenerateGlobalMap(); }

private:
    void ResetSubmapState();
    std::tuple<std::vector<Eigen::Vector3d>,
               std::vector<Eigen::Vector3d>,
               std::vector<Eigen::Vector3d>>
    GenerateLocalMapSplit();
    void ResetLocalMapState();

    std::span<const Submap> LocalMapSubmaps(const int localmap_id) const {
        const auto &submap_ids =
            slam_state_.submaps_per_localmap.at(static_cast<size_t>(localmap_id));
        return submap_graph_.Submaps().subspan(submap_ids.front(), submap_ids.size());
    }
    void ComputeGraphTraversalConstraints(const int current_localmap_query_id,
                                          const int current_localmap_ref_id);
    std::vector<SubmapClosureCandidate> FindSubmapClosureCandidates(
        const std::span<const Submap> &src_submaps,
        const std::span<const Submap> &tgt_submaps,
        const Eigen::Isometry3d &rel_pose_constraint);
    bool RegisterSubmapClosures(const std::vector<SubmapClosureCandidate> &results);
    void OptimizePoseGraph();
    std::vector<Eigen::Vector3d> GenerateGlobalMap() const;

private:
    RetroSlamConfig config_;
    double hausdorff_distance_threshold_ = 0.0;

    SlamState slam_state_{};
    std::vector<Eigen::Isometry3d> local_trajectory_;
    std::vector<Eigen::Matrix<double, 6, 6>> hessians_;
    std::vector<size_t> submap_ids_in_local_map_;

    kiss_icp::pipeline::KissICP odometry_pipeline_;
    SubmapGraph submap_graph_;
    LoopCloser closer_;
    PoseGraphOptimizer optimizer_;

    VoxelMap submap_voxel_grid_;
    VoxelMap local_map_voxel_grid_;
    std::vector<Eigen::Vector3d> latest_scan_points_;
    Eigen::Isometry3d latest_scan_pose_ = Eigen::Isometry3d::Identity();

    std::vector<LoopClosure> loop_closures_;
    std::uint64_t graph_version_ = 0;
};
}  // namespace retro_slam
