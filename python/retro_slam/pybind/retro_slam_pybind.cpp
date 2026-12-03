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
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/stl_bind.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "kiss_icp/pipeline/KissICP.hpp"
#include "retro_slam/RetroSlamConfig.h"
#include "retro_slam/retro_slam.hpp"
#include "stl_vector_eigen.h"

namespace py = pybind11;
using namespace py::literals;
PYBIND11_MAKE_OPAQUE(std::vector<Eigen::Vector3d>);

namespace {
template <typename T>
T Get(const py::dict &cfg, const char *key) {
    if (!cfg.contains(key)) {
        throw std::runtime_error(std::string("retro_slam config is missing key '") + key + "'");
    }
    return py::cast<T>(cfg[key]);
}

py::dict AsDict(const py::handle &obj) {
    if (py::isinstance<py::dict>(obj)) {
        return py::reinterpret_borrow<py::dict>(obj);
    }
    if (py::hasattr(obj, "model_dump")) {
        return py::cast<py::dict>(obj.attr("model_dump")());
    }
    throw std::runtime_error("Expected dict or pydantic model with model_dump().");
}

py::list PosesToList(const std::vector<Eigen::Isometry3d> &poses) {
    py::list result;
    for (const auto &pose : poses) {
        result.append(pose.matrix());
    }
    return result;
}
}  // namespace

namespace retro_slam {
kiss_icp::pipeline::KISSConfig ParseOdometryConfig(const py::dict &odometry_cfg) {
    kiss_icp::pipeline::KISSConfig odometry;

    const py::dict pre = AsDict(odometry_cfg[py::str("preprocessing")]);
    odometry.max_range = Get<double>(pre, "max_range");
    odometry.min_range = Get<double>(pre, "min_range");
    odometry.deskew = Get<bool>(pre, "deskew");

    const py::dict mapping = AsDict(odometry_cfg[py::str("mapping")]);
    odometry.voxel_size = Get<double>(mapping, "voxel_size");
    odometry.max_points_per_voxel = Get<int>(mapping, "max_points_per_voxel");

    const py::dict registration = AsDict(odometry_cfg[py::str("registration")]);
    odometry.max_num_iterations = Get<int>(registration, "max_num_iterations");
    odometry.convergence_criterion = Get<double>(registration, "convergence_criterion");
    odometry.max_num_threads = Get<int>(registration, "max_num_threads");

    const py::dict adaptive = AsDict(odometry_cfg[py::str("adaptive_threshold")]);
    odometry.min_motion_th = Get<double>(adaptive, "min_motion_th");
    odometry.initial_threshold = Get<double>(adaptive, "initial_threshold");

    return odometry;
}

LoopCloserConfig ParseLoopCloserConfig(const py::dict &loop_closer_cfg) {
    LoopCloserConfig config;
    config.fitness_threshold = Get<double>(loop_closer_cfg, "fitness_threshold");

    const py::dict detector = AsDict(loop_closer_cfg[py::str("detector")]);
    config.detector.density_map_resolution = Get<float>(detector, "density_map_resolution");
    config.detector.density_threshold = Get<float>(detector, "density_threshold");
    config.detector.hamming_distance_threshold = Get<int>(detector, "hamming_distance_threshold");
    config.inliers_threshold = Get<std::size_t>(detector, "inliers_threshold");
    return config;
}

LocalMapperConfig ParseLocalMapperConfig(const py::dict &local_mapper_cfg) {
    LocalMapperConfig config;
    config.submap_voxel_size = Get<double>(local_mapper_cfg, "submap_voxel_size");
    config.submap_splitting_distance = Get<double>(local_mapper_cfg, "submap_splitting_distance");
    config.localmap_voxel_size = Get<double>(local_mapper_cfg, "localmap_voxel_size");
    config.localmap_splitting_distance =
        Get<double>(local_mapper_cfg, "localmap_splitting_distance");
    return config;
}

PoseGraphOptimizerConfig ParsePoseGraphOptimizerConfig(const py::dict &pgo_cfg) {
    PoseGraphOptimizerConfig config;
    config.max_iterations = Get<int>(pgo_cfg, "max_iterations");
    config.verbose = Get<bool>(pgo_cfg, "verbose");
    return config;
}

RetroSlamConfig GetConfigFromPython(const py::handle &cfg_obj) {
    RetroSlamConfig config;
    const py::dict cfg = AsDict(cfg_obj);
    config.out_dir = Get<std::string>(cfg, "out_dir");
    config.odometry = ParseOdometryConfig(AsDict(cfg[py::str("odometry")]));
    config.loop_closer = ParseLoopCloserConfig(AsDict(cfg[py::str("loop_closer")]));
    config.local_mapper = ParseLocalMapperConfig(AsDict(cfg[py::str("local_mapper")]));
    config.pose_graph_optimizer =
        ParsePoseGraphOptimizerConfig(AsDict(cfg[py::str("pose_graph_optimizer")]));
    return config;
}
}  // namespace retro_slam

PYBIND11_MODULE(retro_slam_pybind, m) {
    using namespace retro_slam;

    auto vector3dvector = pybind_eigen_vector_of_vector<Eigen::Vector3d>(
        m, "_Vector3dVector", "std::vector<Eigen::Vector3d>",
        py::py_array_to_vectors<Eigen::Vector3d>);
    py::bind_vector<std::vector<LoopClosure>>(m, "ClosuresVector");

    py::class_<LoopClosure>(m, "LoopClosure")
        .def(py::init<int, int>(), "ref_scan_id"_a, "query_scan_id"_a)
        .def_readonly("ref_scan_id", &LoopClosure::ref_scan_id)
        .def_readonly("query_scan_id", &LoopClosure::query_scan_id)
        .def("__iter__", [](const LoopClosure &self) {
            return py::iter(py::make_tuple(self.ref_scan_id, self.query_scan_id));
        });

    py::class_<RetroSLAM>(m, "_RetroSLAM")
        .def(py::init([](const py::object &cfg) {
                 return std::make_unique<RetroSLAM>(GetConfigFromPython(cfg));
             }),
             "config"_a)
        .def("_process_scan", &RetroSLAM::ProcessScan, "scan_points"_a, "scan_timestamps"_a)
        .def("_exit", &RetroSLAM::Exit)
        .def("_dump_metadata", &RetroSLAM::DumpMetadata, "results_dir"_a)
        .def_property_readonly("_graph_version", &RetroSLAM::GraphVersion)
        .def("_poses", [](const RetroSLAM &slam) { return PosesToList(slam.Poses()); })
        .def("_submap_keyposes",
             [](const RetroSLAM &slam) { return PosesToList(slam.SubmapKeyposes()); })
        .def("_local_map_keyposes",
             [](const RetroSLAM &slam) { return PosesToList(slam.LocalMapKeyposes()); })
        .def("_global_map_points", &RetroSLAM::GlobalMapPoints)
        .def("_loop_closures", &RetroSLAM::LoopClosures)
        .def("_latest_state_snapshot", [](const RetroSLAM &slam) {
            return py::make_tuple(slam.LatestScanPoints(), slam.LatestScanPose().matrix(),
                                  slam.CurrentKeypose().matrix(),
                                  PosesToList(slam.LocalTrajectory()));
        });
}
