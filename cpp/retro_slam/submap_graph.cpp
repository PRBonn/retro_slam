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
#include "submap_graph.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <sophus/se3.hpp>
#include <vector>

#include "kiss_icp/core/Registration.hpp"
#include "kiss_icp/core/VoxelHashMap.hpp"
#include "kiss_icp/pipeline/KissICP.hpp"

namespace {
constexpr double kKernelScaleFactor = 3.0;
constexpr double kVoxelSize = 0.5;
const double kIcpThreshold = std::sqrt(kKernelScaleFactor) * kVoxelSize;
}  // namespace

namespace retro_slam {
SubmapGraph::SubmapGraph(const kiss_icp::pipeline::KISSConfig &odometry_config)
    : current_submap_id_(0), odometry_config_(odometry_config) {
    graph_.emplace_back(0, 0, Eigen::Isometry3d::Identity());
}

std::vector<Eigen::Isometry3d> SubmapGraph::Keyposes() const {
    std::vector<Eigen::Isometry3d> poses(graph_.size() - 1);
    std::transform(graph_.cbegin(), graph_.cend() - 1, poses.begin(),
                   [](const auto &submap) { return submap.keypose_; });
    return poses;
}

void SubmapGraph::FinalizeSubmap(const std::vector<Eigen::Isometry3d> &local_trajectory,
                                 const std::vector<Eigen::Vector3d> &pointcloud) {
    Submap &submap = graph_.back();
    submap.pcd_ = pointcloud;
    submap.traj_ = local_trajectory;

    current_submap_id_++;
    const size_t scan_id = submap.scan_id_ + submap.traj_.size() - 1;
    graph_.emplace_back(current_submap_id_, scan_id, submap.endpose());
}

void SubmapGraph::UpdateFromPoseGraphEstimates(const std::vector<Eigen::Isometry3d> &estimates) {
    for (auto it = graph_.begin(); it != graph_.end() - 1; ++it) {
        Submap &submap = *it;
        const size_t first_scan_id = submap.scan_id_;
        submap.keypose_ = estimates[first_scan_id];
        const Eigen::Isometry3d inv_keypose = submap.keypose_.inverse();
        for (size_t k = 0; k < submap.traj_.size(); ++k) {
            submap.traj_[k] = inv_keypose * estimates[first_scan_id + k];
        }
    }
    Submap &open_submap = graph_.back();
    open_submap.keypose_ = estimates[open_submap.scan_id_];
}

Result SubmapGraph::RegisterSubmaps(const int source_id,
                                    const int target_id,
                                    const Eigen::Isometry3d &initial_guess) const {
    kiss_icp::Registration registration_pipeline(odometry_config_.max_num_iterations,
                                                 odometry_config_.convergence_criterion, 0);
    const auto &source_points = graph_[static_cast<size_t>(source_id)].pcd_;
    const auto &target_points = graph_[static_cast<size_t>(target_id)].pcd_;
    kiss_icp::VoxelHashMap target_map(kVoxelSize, odometry_config_.max_range);
    target_map.AddPoints(target_points);
    const Sophus::SE3d pose = registration_pipeline.AlignPointsToMap(
        source_points, target_map, Sophus::SE3d(initial_guess.matrix()), kIcpThreshold,
        kKernelScaleFactor);
    const Eigen::Matrix<double, 6, 6> hessian =
        registration_pipeline.GetHessian(source_points, target_map, pose, kIcpThreshold);
    return {Eigen::Isometry3d(pose.matrix()), hessian, registration_pipeline.fitness_};
}
}  // namespace retro_slam
