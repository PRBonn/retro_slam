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
#include <span>
#include <vector>

#include "kiss_icp/pipeline/KissICP.hpp"

namespace retro_slam {
struct Result {
    Eigen::Isometry3d refined_pose;
    Eigen::Matrix<double, 6, 6> hessian;
    double fitness_score;
};

struct Submap {
    Submap(const size_t submap_id, const size_t scan_id, const Eigen::Isometry3d &keypose)
        : submap_id_(submap_id), scan_id_(scan_id), keypose_(keypose.matrix()) {}

    Eigen::Isometry3d endpose() const { return traj_.empty() ? keypose_ : keypose_ * traj_.back(); }

    size_t submap_id_;
    size_t scan_id_;
    Eigen::Isometry3d keypose_;
    std::vector<Eigen::Isometry3d> traj_;  // Scan poses relative to the submap keypose
    std::vector<Eigen::Vector3d> pcd_;     // Pointcloud of the submap in the submap frame
};

class SubmapGraph {
public:
    SubmapGraph(const kiss_icp::pipeline::KISSConfig &odometry_config);

    const Submap &operator[](const size_t id) const { return graph_.at(id); }
    std::span<const Submap> Submaps() const {
        return std::span<const Submap>(graph_.begin(), graph_.end() - 1);
    }
    std::vector<Eigen::Isometry3d> Keyposes() const;

    const Submap &CurrentSubmap() const { return graph_.back(); }
    size_t CurrentSubmapId() const { return current_submap_id_; }
    Eigen::Isometry3d CurrentKeypose() const { return graph_.back().keypose_; }

    void FinalizeSubmap(const std::vector<Eigen::Isometry3d> &local_trajectory,
                        const std::vector<Eigen::Vector3d> &pointcloud);

    // Overwrite keyposes and relative trajectories from pose graph estimates
    void UpdateFromPoseGraphEstimates(const std::vector<Eigen::Isometry3d> &estimates);

    Result RegisterSubmaps(const int source_id,
                           const int target_id,
                           const Eigen::Isometry3d &initial_guess) const;

private:
    size_t current_submap_id_ = 0;
    std::vector<Submap> graph_;
    kiss_icp::pipeline::KISSConfig odometry_config_;
};
}  // namespace retro_slam
