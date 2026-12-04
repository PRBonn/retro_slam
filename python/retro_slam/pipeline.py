# MIT License
#
# Copyright (c) 2026 Saurabh Gupta.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
import datetime
import os
import time
from pathlib import Path
from typing import Optional

import numpy as np
from pyquaternion import Quaternion
from tqdm import trange

from retro_slam.config import load_config, write_config
from retro_slam.metrics import sequence_error
from retro_slam.slam import RetroSLAM
from retro_slam.tools.pipeline_results import PipelineResults
from retro_slam.visualizers.visualizer import StubViz, Viz


class SlamPipeline:
    def __init__(
        self,
        dataset,
        config_file: Optional[Path] = None,
        visualize: bool = False,
        n_scans: int = -1,
    ):
        self._dataset = dataset
        self._n_scans = min(n_scans, len(self._dataset)) if n_scans > 0 else len(self._dataset)
        self.slam_config = load_config(config_file)
        self.results_dir = None

        self.results = PipelineResults()
        self.times = np.zeros(self._n_scans)
        self.poses = np.zeros((self._n_scans, 4, 4))
        self.has_gt = hasattr(self._dataset, "gt_poses")
        self.gt_poses = self._dataset.gt_poses[0 : self._n_scans] if self.has_gt else None

        self.dataset_name = self._dataset.__class__.__name__
        self.dataset_sequence = (
            self._dataset.sequence_id
            if hasattr(self._dataset, "sequence_id")
            else os.path.basename(self._dataset.data_dir)
        )

        self.retro_slam = RetroSLAM(self.slam_config)

        self.viz = Viz() if visualize else StubViz()

    def run(self):
        self._create_output_dir()
        self._run_pipeline()
        self._run_evaluation()
        self._dump_metadata()
        self._plot_trajectory()
        return self.results

    def _run_pipeline(self):
        for scan_idx in trange(0, self._n_scans, unit=" frames", dynamic_ncols=True):
            scan, timestamps = self._dataset[scan_idx]
            start_time = time.perf_counter_ns()
            self.retro_slam.process_scan(scan, timestamps)
            self.times[scan_idx] = time.perf_counter_ns() - start_time
            self.viz.log_slam_state(self.retro_slam)
        self.retro_slam.exit()
        self.viz.log_global_map(self.retro_slam)
        self.poses = self.retro_slam.poses

    def _run_evaluation(self):
        if self.has_gt:
            ate_trans, rpe_trans = sequence_error(self.gt_poses, self.poses)
            self.results.append(desc="RPE (translation)", units="%", value=rpe_trans)
            self.results.append(desc="ATE (translation)", units="m", value=ate_trans)

        fps = self._get_fps()
        avg_fps = int(np.floor(fps))
        avg_ms = int(np.ceil(1e3 / fps)) if fps > 0 else 0
        self.results.append(desc="Average Frequency", units="Hz", value=avg_fps, trunc=True)
        self.results.append(desc="Average Runtime", units="ms", value=avg_ms, trunc=True)

        self.results.append(
            desc="Number of loop closures found",
            units="closures",
            value=len(self.retro_slam.loop_closures),
        )

    def _plot_trajectory(self):
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots()
        ax.scatter(self.poses[:, 0, 3], self.poses[:, 1, 3], s=0.1, color="black")
        for ref_submap_id, query_submap_id in self.retro_slam.loop_closures:
            p_i = self.retro_slam.submap_keyposes[ref_submap_id, :3, 3]
            p_j = self.retro_slam.submap_keyposes[query_submap_id, :3, 3]
            ax.plot([p_i[0], p_j[0]], [p_i[1], p_j[1]], color="red", linewidth=1)
        fig.savefig(os.path.join(self.results_dir, "trajectory.png"), dpi=300, bbox_inches="tight")
        plt.close(fig)

    @staticmethod
    def save_poses_kitti_format(filename: str, poses: np.ndarray):
        np.savetxt(fname=f"{filename}_kitti.txt", X=poses[:, :3].reshape(-1, 12))

    @staticmethod
    def save_poses_tum_format(filename, poses, timestamps):
        tum_data = np.zeros((len(poses), 8))
        for idx, pose in enumerate(poses):
            try:
                qw, qx, qy, qz = Quaternion(matrix=pose, atol=0.01).elements
            except ValueError as e:
                raise ValueError(f"Pose {idx} does not have a valid rotation matrix") from e
            tx, ty, tz = pose[:3, 3]
            tum_data[idx] = np.r_[float(timestamps[idx]), tx, ty, tz, qx, qy, qz, qw]
        np.savetxt(fname=f"{filename}_tum.txt", X=tum_data, fmt="%.4f")

    def _calibrate_poses(self, poses):
        return (
            self._dataset.apply_calibration(poses)
            if hasattr(self._dataset, "apply_calibration")
            else poses
        )

    def _get_frames_timestamps(self):
        return (
            self._dataset.get_frames_timestamps()
            if hasattr(self._dataset, "get_frames_timestamps")
            else np.arange(0, self._n_scans, 1.0)
        )

    def _save_poses(self, filename: str, poses, timestamps):
        self.save_poses_kitti_format(filename, poses)
        self.save_poses_tum_format(filename, poses, timestamps)

    def _write_gt_poses(self):
        if not self.has_gt:
            return
        self._save_poses(
            filename=f"{self.results_dir}/{self.dataset_sequence}_gt",
            poses=self._calibrate_poses(self.gt_poses),
            timestamps=self._get_frames_timestamps(),
        )

    def _write_estimated_poses(self):
        self._save_poses(
            filename=f"{self.results_dir}/{self.dataset_sequence}_est",
            poses=self._calibrate_poses(self.poses),
            timestamps=self._get_frames_timestamps(),
        )

    def _write_submap_keyposes(self):
        self.save_poses_kitti_format(
            filename=f"{self.results_dir}/{self.dataset_sequence}_submap_keyposes",
            poses=self._calibrate_poses(self.retro_slam.submap_keyposes),
        )

    def _write_local_map_keyposes(self):
        self.save_poses_kitti_format(
            filename=f"{self.results_dir}/{self.dataset_sequence}_local_map_keyposes",
            poses=self._calibrate_poses(self.retro_slam.local_map_keyposes),
        )

    def _write_loop_closures(self):
        loop_closure_indices = np.array(
            [[i, j] for i, j in self.retro_slam.loop_closures], dtype=int
        )
        np.savetxt(
            fname=f"{self.results_dir}/{self.dataset_sequence}_loop_closures.txt",
            X=loop_closure_indices,
            fmt="%i",
        )

    def _get_fps(self):
        times_nozero = self.times[self.times != 0]
        total_time_s = np.sum(times_nozero) * 1e-9
        return float(times_nozero.shape[0] / total_time_s) if total_time_s > 0 else 0

    def _dump_metadata(self):
        write_config(self.slam_config, os.path.join(self.results_dir, "config.yml"))
        self.results.log_to_file(
            f"{self.results_dir}/result_metrics.log", f"Results for {self.dataset_name}"
        )
        self._write_gt_poses()
        self._write_estimated_poses()
        self._write_submap_keyposes()
        self._write_local_map_keyposes()
        self._write_loop_closures()
        self.retro_slam.dump_metadata(self.results_dir)

    @staticmethod
    def _get_results_dir(out_dir: str):
        def get_current_timestamp() -> str:
            return datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

        results_dir = os.path.join(os.path.realpath(out_dir), get_current_timestamp())
        latest_dir = os.path.join(os.path.realpath(out_dir), "latest")
        os.makedirs(results_dir, exist_ok=True)
        os.unlink(latest_dir) if os.path.lexists(latest_dir) else None
        os.symlink(results_dir, latest_dir)
        return results_dir

    def _create_output_dir(self):
        self.results_dir = self._get_results_dir(self.slam_config.out_dir)
