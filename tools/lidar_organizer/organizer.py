import json
from pathlib import Path

import numpy as np


def load_settings(path):
    # The organizer's own file names the sensor; the lidar's geometry and input topic come from the sensor config.
    path = Path(path)
    own = json.loads(path.read_text(encoding="utf-8"))
    sensors = json.loads((path.parent / own["sensor_config"]).read_text(encoding="utf-8"))
    lidar = sensors["sensors"][own["sensor"]]
    return {**own, "lidar": lidar, "input_topic": lidar["outputs"]["points"]["ros_topic"]}


class LidarGridOrganizer:
    @classmethod
    def from_lidar(cls, lidar):
        # One column per firing in a full turn, one row per beam.
        reports, scan_hz = lidar["reports_per_second"], lidar["nominal_scan_hz"]
        if reports % scan_hz:
            raise ValueError("reports_per_second must be a multiple of nominal_scan_hz")
        low, high = lidar["elevation_deg"]
        return cls(reports // scan_hz, lidar["vertical_channels"], low, high)

    def __init__(self, width, height, min_elevation_deg, max_elevation_deg):
        self.width = width
        self.height = height
        self.min_elevation = np.radians(min_elevation_deg)
        self.max_elevation = np.radians(max_elevation_deg)
        self.azimuth_step = 2 * np.pi / width
        self.elevation_step = (self.max_elevation - self.min_elevation) / (height - 1)
        self.dropped = 0
        self.collisions = 0

    def nvblox_params(self):
        # nvblox must be told the same grid, or it rejects the cloud.
        return {
            "lidar_width": self.width,
            "lidar_height": self.height,
            "use_non_equal_vertical_fov_lidar_params": True,
            "min_angle_below_zero_elevation_rad": round(float(-self.min_elevation), 4),
            "max_angle_above_zero_elevation_rad": round(float(self.max_elevation), 4),
        }

    def cells(self, points):
        # Row from elevation (row 0 = lowest beam), column from azimuth (column 0 = -180 deg).
        x, y, z = points[:, 0], points[:, 1], points[:, 2]
        azimuth = np.arctan2(y, x)
        elevation = np.arctan2(z, np.hypot(x, y))
        column = np.rint((azimuth + np.pi) / self.azimuth_step).astype(np.int64) % self.width
        row = np.rint((elevation - self.min_elevation) / self.elevation_step).astype(np.int64)
        return row, column

    def organize(self, points):
        grid = np.full((self.height, self.width, 3), np.nan, dtype=np.float32)
        points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        row, column = self.cells(points)
        inside = (row >= 0) & (row < self.height)
        self.dropped = int(np.count_nonzero(~inside))
        row, column, points = row[inside], column[inside], points[inside]
        self.collisions = len(row) - len(np.unique(row * self.width + column))
        # Two points in one cell: write far to near, so the nearest one stays.
        order = np.argsort(-np.linalg.norm(points, axis=1))
        grid[row[order], column[order]] = points[order]
        return grid


class TurnCollector:
    # Gathers slices until they span one full turn of scan time, then hands them over.
    def __init__(self, period_s):
        self.period_s = period_s
        self.start = None
        self.slices = []

    def add(self, stamp_s, item):
        # Time going backwards means the sim was reset: start over.
        if self.start is not None and stamp_s < (self.slices[-1][0] if self.slices else self.start):
            self.start, self.slices = None, []
        if self.start is None:
            self.start = stamp_s
        self.slices.append((stamp_s, item))
        if stamp_s - self.start < self.period_s - 1e-6:
            return None
        turn, self.slices, self.start = self.slices, [], stamp_s
        return turn


def matrix_from_pose(translation, quaternion_xyzw):
    x, y, z, w = quaternion_xyzw
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    matrix[:3, 3] = translation
    return matrix


def transform_points(points, matrix):
    return np.asarray(points, dtype=np.float64) @ matrix[:3, :3].T + matrix[:3, 3]
