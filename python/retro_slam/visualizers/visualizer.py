# MIT License
#
# Copyright (c) 2025 Meher V.R. Malladi.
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
from abc import ABC

import numpy as np

from retro_slam.slam import RetroSLAM


def color_by_height(points: np.ndarray) -> np.ndarray:
    h = points[:, 2]
    lo, hi = np.percentile(h, 1), np.percentile(h, 99)
    t = (h - lo) / max(hi - lo, 1e-9)

    r = np.abs(2.0 * t - 0.5) * 255
    g = np.sin(np.pi * t) * 255
    b = np.cos(0.5 * np.pi * t) * 255

    colors = np.clip(np.stack([r, g, b], axis=-1), 0, 255).astype(np.uint8)
    return colors


class StubViz(ABC):
    def __init__(self):
        pass

    def log_slam_state(self, *args, **kwargs):
        pass

    def log_graph(self, *args, **kwargs):
        pass

    def log_global_map(self, *args, **kwargs):
        pass


class Viz(StubViz):
    def __init__(self):
        try:
            import rerun as rr
        except ImportError as e:
            raise ImportError(
                "Visualization requires rerun: pip install 'retro-slam[all]' or rerun-sdk"
            ) from e
        self._rr = rr
        self._rr.init("retro_slam")
        self._rr.spawn(memory_limit="2GB")
        self.frame_id = 0
        self._logged_graph_version = None

    def log_slam_state(self, slam_object: RetroSLAM):
        self._rr.set_time("frame_id", sequence=self.frame_id)
        frame = slam_object.latest_state_snapshot
        pose = frame["latest_scan_pose"]
        self._rr.log(
            "world/view_anchor",
            self._rr.Transform3D(translation=pose[:3, 3], mat3x3=pose[:3, :3]),
        )
        local_trajectory = frame["local_trajectory"]
        if len(local_trajectory) > 0:
            positions = (frame["current_keypose"] @ local_trajectory)[:, :3, 3]
            self._rr.log("world/local_trajectory", self._rr.LineStrips3D([positions]))

        scan = frame["latest_scan"]
        if len(scan) > 0:
            scan_world = (pose[:3, :3] @ scan.T).T + pose[:3, 3]
            colors = color_by_height(scan_world)
            self._rr.log(
                "world/latest_scan",
                self._rr.Points3D(scan_world, radii=0.075, colors=colors),
            )

        version = slam_object.graph_version
        if version != self._logged_graph_version:
            self._logged_graph_version = version
            self.log_graph(slam_object)

        self.frame_id += 1

    def log_graph(self, slam_object: RetroSLAM):
        poses = slam_object.poses
        submap_keyposes = slam_object.submap_keyposes
        if len(poses) > 0:
            self._rr.log("world/global_trajectory", self._rr.LineStrips3D([poses[:, :3, 3]]))
        if len(submap_keyposes) > 0:
            key_positions = submap_keyposes[:, :3, 3]
            self._rr.log(
                "world/submap_keyposes",
                self._rr.Points3D(key_positions, radii=0.5, colors=[255, 184, 75]),
            )

        closures = slam_object.loop_closures
        if len(closures) > 0:
            self._rr.log(
                f"world/loop_closures",
                self._rr.LineStrips3D(
                    [
                        np.array([submap_keyposes[i][:3, 3], submap_keyposes[j][:3, 3]])
                        for i, j in closures
                    ],
                    radii=0.5,
                    colors=[0, 255, 0],
                ),
            )

    def log_global_map(self, slam_object: RetroSLAM):
        global_map_points = slam_object.global_map_points
        if len(global_map_points) > 0:
            self._rr.log(
                "world/global_map",
                self._rr.Points3D(
                    global_map_points, radii=0.05, colors=color_by_height(global_map_points)
                ),
            )
        self._rr.set_time("frame_id", sequence=self.frame_id)
