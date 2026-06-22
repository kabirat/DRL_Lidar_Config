"""LiDAR / point-cloud processing utilities.

This module calculates the processing FOV from the selected geometry and
converts PointCloud2 data into a fixed-length RL observation vector.
"""

import math
from typing import Iterable, List, Sequence, Tuple

import numpy as np
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2

from config import LidarConfig


class LidarProcessor:
    """Convert raw point-cloud data into fixed angular bins for RL."""

    def __init__(self, environment_dim: int, config: LidarConfig):
        self.environment_dim = environment_dim
        self.config = config

        self.fov_rad = self._calculate_processing_fov_rad(
            config.h_mm, config.L_mm
        )
        self.fov_deg = math.degrees(self.fov_rad)

        # For RL state bins, divide the full FOV by the number of bins.
        self.bin_width_rad = self.fov_rad / self.environment_dim
        self.bin_width_deg = math.degrees(self.bin_width_rad)

        self.gaps = self._build_angle_bins()

        print(
            "Calculated processing FOV: {:.3f} rad ({:.2f} deg)".format(
                self.fov_rad, self.fov_deg
            )
        )
        print(
            "RL bin spacing: {:.3f} rad ({:.2f} deg)".format(
                self.bin_width_rad, self.bin_width_deg
            )
        )
        print("Number of RL bins:", len(self.gaps))

    @staticmethod
    def _calculate_processing_fov_rad(h_mm: float, L_mm: float) -> float:
        """Calculate FOV using theta = 2 * atan(h / (2L))."""
        if L_mm <= 0:
            raise ValueError("L_mm must be greater than zero")
        return 2.0 * math.atan(h_mm / (2.0 * L_mm))

    def _build_angle_bins(self) -> List[Tuple[float, float]]:
        """Create angular bins centered on the robot's forward direction."""
        angle_min = -self.fov_rad / 2.0
        return [
            (
                angle_min + i * self.bin_width_rad,
                angle_min + (i + 1) * self.bin_width_rad,
            )
            for i in range(self.environment_dim)
        ]

    def empty_scan(self) -> np.ndarray:
        """Return a default scan vector filled with max range."""
        return np.ones(self.environment_dim) * self.config.max_range_m

    def pointcloud_to_bins(self, msg: PointCloud2) -> np.ndarray:
        """Reduce PointCloud2 readings into minimum distance per angular bin."""
        points = pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        velodyne_data = self.empty_scan()

        for point in points:
            x, y, z = point
            if z <= self.config.min_z_m:
                continue

            distance_xy = math.hypot(x, y)
            if distance_xy == 0.0:
                continue

            # Angle relative to the robot's forward x-axis.
            beta = math.atan2(y, x)
            distance = math.sqrt(x**2 + y**2 + z**2)

            bin_index = self._angle_to_bin_index(beta)
            if bin_index is not None:
                velodyne_data[bin_index] = min(velodyne_data[bin_index], distance)

        return velodyne_data

    def _angle_to_bin_index(self, angle_rad: float):
        """Return the bin index for an angle, or None if outside processing FOV."""
        angle_min = -self.fov_rad / 2.0
        angle_max = self.fov_rad / 2.0

        if not (angle_min <= angle_rad < angle_max):
            return None

        index = int((angle_rad - angle_min) / self.bin_width_rad)
        return min(max(index, 0), self.environment_dim - 1)
