"""Offline checks for tools/lidar_organizer (numpy only; the bag check needs rosbags, the message checks need ROS 2).

    python3 tests/check_lidar_organizer.py
"""

import sys
import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools" / "lidar_organizer"))
from organizer import LidarGridOrganizer, TurnCollector, load_settings, matrix_from_pose, transform_points  # noqa: E402

CONFIG = REPO / "config" / "lidar_organizer.json"
BAG = REPO / "experiments" / "odom" / "bags" / "line1"


def make_organizer():
    return LidarGridOrganizer.from_lidar(load_settings(CONFIG)["lidar"])


def beam(org, row, column):
    # Azimuth and elevation (deg) of a cell's centre.
    return (-180.0 + column * np.degrees(org.azimuth_step),
            np.degrees(org.min_elevation) + row * np.degrees(org.elevation_step))


def point(azimuth_deg, elevation_deg, distance=5.0):
    a, e = np.radians(azimuth_deg), np.radians(elevation_deg)
    return np.array([distance * np.cos(e) * np.cos(a), distance * np.cos(e) * np.sin(a), distance * np.sin(e)])


class ConfigCheck(unittest.TestCase):
    def test_grid_comes_from_the_sensor_config(self):
        settings = load_settings(CONFIG)
        lidar = settings["lidar"]
        org = LidarGridOrganizer.from_lidar(lidar)
        self.assertEqual(org.width, lidar["reports_per_second"] // lidar["nominal_scan_hz"])
        self.assertEqual(org.height, lidar["vertical_channels"])
        self.assertEqual(settings["input_topic"], lidar["outputs"]["points"]["ros_topic"])

    def test_uneven_firings_per_turn_are_rejected(self):
        lidar = {**load_settings(CONFIG)["lidar"], "reports_per_second": 4001}
        with self.assertRaises(ValueError):
            LidarGridOrganizer.from_lidar(lidar)

    def test_nvblox_params_match_the_grid(self):
        org = make_organizer()
        params = org.nvblox_params()
        self.assertEqual((params["lidar_width"], params["lidar_height"]), (org.width, org.height))
        self.assertAlmostEqual(params["min_angle_below_zero_elevation_rad"], -org.min_elevation, places=4)
        self.assertAlmostEqual(params["max_angle_above_zero_elevation_rad"], org.max_elevation, places=4)


class CellCheck(unittest.TestCase):
    def setUp(self):
        self.org = make_organizer()

    def test_beam_angles_land_in_their_own_cell(self):
        last_row, last_column = self.org.height - 1, self.org.width - 1
        for row in (0, last_row // 2, last_row):
            for column in (0, last_column // 2, last_column):
                r, c = self.org.cells(point(*beam(self.org, row, column))[None])
                self.assertEqual((int(r[0]), int(c[0])), (row, column))

    def test_plus_and_minus_180_are_the_same_column(self):
        _, a = self.org.cells(point(180.0, 0.0)[None])
        _, b = self.org.cells(point(-180.0, 0.0)[None])
        self.assertEqual(int(a[0]), int(b[0]))


class OrganizeCheck(unittest.TestCase):
    def setUp(self):
        self.org = make_organizer()

    def test_full_scan_fills_every_cell_once(self):
        org = self.org
        pts = np.array([point(*beam(org, r, c)) for r in range(org.height) for c in range(org.width)])
        grid = org.organize(pts)
        self.assertEqual(grid.shape, (org.height, org.width, 3))
        self.assertTrue(np.isfinite(grid).all())
        self.assertEqual(self.org.collisions, 0)
        self.assertEqual(self.org.dropped, 0)

    def test_points_keep_their_xyz(self):
        p = point(10.0, 0.0, distance=3.0)
        grid = self.org.organize(p[None])
        r, c = self.org.cells(p[None])
        np.testing.assert_allclose(grid[r[0], c[0]], p, atol=1e-5)

    def test_empty_cells_are_nan(self):
        grid = self.org.organize(point(0.0, 0.0)[None])
        self.assertEqual(int(np.isfinite(grid[..., 0]).sum()), 1)

    def test_outside_the_beams_is_dropped(self):
        below = np.degrees(self.org.min_elevation) - 2 * np.degrees(self.org.elevation_step)
        above = np.degrees(self.org.max_elevation) + 2 * np.degrees(self.org.elevation_step)
        self.org.organize(np.array([point(0.0, below), point(0.0, above)]))
        self.assertEqual(self.org.dropped, 2)

    def test_nan_and_inf_input_is_ignored(self):
        grid = self.org.organize(np.array([[np.nan, 0, 0], [np.inf, 1, 1], point(0.0, 0.0)]))
        self.assertEqual(int(np.isfinite(grid[..., 0]).sum()), 1)

    def test_nearest_point_wins_a_shared_cell(self):
        near, far = point(0.0, 0.0, 2.0), point(0.0, 0.0, 9.0)
        grid = self.org.organize(np.array([near, far]))
        r, c = self.org.cells(near[None])
        np.testing.assert_allclose(grid[r[0], c[0]], near, atol=1e-5)
        self.assertEqual(self.org.collisions, 1)


class NvbloxCommandCheck(unittest.TestCase):
    def test_command_uses_the_yaml_and_the_grid_from_config(self):
        from run_nvblox import nvblox_command
        settings = load_settings(CONFIG)
        command = nvblox_command(settings, CONFIG.parent)
        org = make_organizer()
        self.assertEqual(command[command.index("--params-file") + 1], str(CONFIG.parent / settings["nvblox_params"]))
        self.assertIn(f"pointcloud:={settings['output_topic']}", command)
        self.assertIn(f"lidar_width:={org.width}", command)
        self.assertIn(f"lidar_height:={org.height}", command)
        self.assertTrue((CONFIG.parent / settings["nvblox_params"]).exists())


class TurnCheck(unittest.TestCase):
    def setUp(self):
        self.period = 1.0 / load_settings(CONFIG)["lidar"]["nominal_scan_hz"]
        self.dt = self.period * 0.3

    def feed(self, collector, start, count):
        return [collector.add(start + i * self.dt, i) for i in range(count)]

    def test_hands_over_once_a_full_turn_of_time_is_covered(self):
        out = self.feed(TurnCollector(self.period), 0.0, 9)
        turns = [t for t in out if t is not None]
        self.assertEqual(len(turns), 2)
        for turn in turns:
            self.assertGreaterEqual(turn[-1][0] - turn[0][0] + self.dt, self.period - 1e-9)

    def test_each_slice_is_used_once(self):
        out = self.feed(TurnCollector(self.period), 0.0, 9)
        used = [item for t in out if t is not None for _, item in t]
        self.assertEqual(len(used), len(set(used)))

    def test_time_going_backwards_starts_over(self):
        collector = TurnCollector(self.period)
        self.feed(collector, 10.0, 2)
        self.assertIsNone(collector.add(0.0, "after reset"))
        self.assertEqual([item for _, item in collector.slices], ["after reset"])


class DeskewCheck(unittest.TestCase):
    def test_identity_pose_keeps_points(self):
        pts = np.array([[1.0, 2.0, 3.0]])
        np.testing.assert_allclose(transform_points(pts, matrix_from_pose((0, 0, 0), (0, 0, 0, 1))), pts)

    def test_moving_lidar_sees_a_fixed_point_in_one_place_after_deskew(self):
        half = np.sqrt(0.5)
        world_a = matrix_from_pose((0.0, 0.0, 1.3), (0, 0, 0, 1))
        world_b = matrix_from_pose((0.5, 0.2, 1.3), (0, 0, half, half))  # moved and turned 90 deg
        wall = np.array([[4.0, 1.0, 0.5]])
        in_a = transform_points(wall, np.linalg.inv(world_a))
        in_b = transform_points(wall, np.linalg.inv(world_b))
        a_to_b = np.linalg.inv(world_b) @ world_a
        np.testing.assert_allclose(transform_points(in_a, a_to_b), in_b, atol=1e-9)

    def test_two_half_turns_fill_both_halves_of_the_grid(self):
        org = make_organizer()
        front = np.array([point(a, 0.0) for a in range(-80, 81, 10)])
        back = np.array([point(a, 0.0) for a in list(range(100, 181, 10)) + list(range(-170, -99, 10))])
        grid = org.organize(np.concatenate([front, back]))
        _, cols = org.cells(np.concatenate([front, back]))
        self.assertTrue(np.isfinite(grid[:, cols, 0]).any(axis=0).all())


try:
    import sensor_msgs  # noqa: F401
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False


@unittest.skipUnless(HAVE_ROS, "ROS 2 (sensor_msgs) not available")
class ConversionCheck(unittest.TestCase):
    def setUp(self):
        from std_msgs.msg import Header
        from node import cloud_from_grid, points_from_cloud
        self.to_cloud, self.to_points = cloud_from_grid, points_from_cloud
        self.header = Header(frame_id="g1_lidar")
        self.grid = np.full((3, 4, 3), np.nan, np.float32)
        self.grid[0, 1] = [1, 2, 3]
        self.grid[2, 3] = [4, 5, 6]

    def test_cloud_has_the_grid_shape(self):
        msg = self.to_cloud(self.grid, self.header)
        self.assertEqual((msg.height, msg.width, msg.point_step, msg.row_step), (3, 4, 12, 48))
        self.assertEqual([(f.name, f.offset) for f in msg.fields], [("x", 0), ("y", 4), ("z", 8)])
        self.assertFalse(msg.is_dense)
        self.assertEqual(msg.header.frame_id, "g1_lidar")

    def test_round_trip_keeps_finite_points_in_order(self):
        pts = self.to_points(self.to_cloud(self.grid, self.header))
        self.assertEqual(pts.shape, (12, 3))
        finite = pts[np.isfinite(pts).all(axis=1)]
        np.testing.assert_array_equal(finite, [[1, 2, 3], [4, 5, 6]])


@unittest.skipUnless(BAG.exists(), "recorded bag not present")
class RecordedBagCheck(unittest.TestCase):
    def test_real_slices_fit_the_grid(self):
        try:
            from rosbags.rosbag2 import Reader
            from rosbags.typesys import Stores, get_typestore
        except ImportError:
            self.skipTest("rosbags not installed")
        ts = get_typestore(Stores.ROS2_HUMBLE)
        org = make_organizer()
        slices = points = collisions = dropped = 0
        rows_used = set()
        with Reader(BAG) as reader:
            for conn, _, raw in reader.messages():
                if conn.topic != "/g1/lidar/points":
                    continue
                msg = ts.deserialize_cdr(raw, conn.msgtype)
                pts = np.frombuffer(bytes(msg.data), np.uint8).reshape(-1, msg.point_step)[:, :12].copy().view(np.float32).reshape(-1, 3)
                grid = org.organize(pts)
                slices += 1
                points += len(pts)
                collisions += org.collisions
                dropped += org.dropped
                rows_used.update(np.nonzero(np.isfinite(grid[..., 0]).any(axis=1))[0].tolist())
                if slices >= 300:
                    break
        print(f"\n  {slices} slices, {points} points, {collisions} collisions, {dropped} dropped, rows used {min(rows_used)}..{max(rows_used)}")
        self.assertGreater(slices, 0)
        self.assertEqual(dropped, 0)
        self.assertLess(collisions, points * 0.001)


if __name__ == "__main__":
    unittest.main(verbosity=2)
