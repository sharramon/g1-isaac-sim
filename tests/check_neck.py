"""Check the sim neck driver's control rule with real USD and a fake clock, without launching Isaac Sim."""

import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

extscache = Path(sys.prefix) / "lib/python3.11/site-packages/isaacsim/extscache"
sys.path.insert(0, str(next(extscache.glob("omni.usd.libs-*"))))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Scripts"))

from pxr import Gf, Usd, UsdGeom
from Neck.sim_neck_driver import SimNeckDriver
from Neck.watchdog import CENTER, HOLD, TRACK, Watchdog
from Neck.neck_keyboard import NeckKeyboard
from Neck import neck
from Neck.neck_ros2 import NeckRos2

YAW = "/World/G1_Robot/torso_link/neck_yaw"
PITCH = YAW + "/neck_pitch"


def neck_cfg(yaw_path=YAW):
    return {
        "max_speed_deg_s": 300, "center_speed_deg_s": 30,
        "axes": {
            "yaw": {"path": yaw_path, "op": "xformOp:rotateZ", "min": -1.4, "max": 1.4, "direction": 1},
            "pitch": {"path": PITCH, "op": "xformOp:rotateY", "min": -0.6, "max": 0.8, "direction": -1},
        },
    }


class SimNeckDriverCheck(unittest.TestCase):
    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory()
        yaw = UsdGeom.Xform.Define(self.stage, YAW)
        yaw.AddTranslateOp().Set(Gf.Vec3d(0.10, 0, 0.44))
        yaw.AddRotateZOp().Set(0.0)
        pitch = UsdGeom.Xform.Define(self.stage, PITCH)
        pitch.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.03))
        pitch.AddRotateYOp().Set(0.0)
        self.now = 0.0
        self.watchdog = Watchdog(0.25, 2.0, clock=lambda: self.now)
        self.driver = SimNeckDriver(self.stage, neck_cfg(), self.watchdog)
        self.driver.start(subscribe=False)
        self.watchdog.on_link(True)

    def pose(self, yaw, pitch):
        self.watchdog.on_pose(SimpleNamespace(armed=True, yaw=yaw, pitch=pitch))

    def run_for(self, seconds, dt=0.01, yaw=None, pitch=None):
        for _ in range(round(seconds / dt)):
            self.now += dt
            if yaw is not None:
                self.pose(yaw, pitch)
            self.driver._tick(dt)

    def angles(self):
        return tuple(ax.value_to_rad(self.driver._goal[ax.name]) for ax in self.driver.axes)

    def rotate(self, path, name):
        return self.stage.GetPrimAtPath(path).GetAttribute(name).Get()

    def test_one_tick_moves_at_most_track_speed(self):
        self.pose(1.0, 0.5)
        self.driver._tick(0.01)
        self.assertEqual(self.driver.state()["mode"], TRACK)
        for angle in self.angles():
            self.assertAlmostEqual(math.degrees(angle), 3.0, places=6)

    def test_reaches_target_exactly_and_stops(self):
        self.run_for(0.5, yaw=1.0, pitch=0.5)
        for got, want in zip(self.angles(), (1.0, 0.5)):
            self.assertAlmostEqual(got, want, places=9)

    def test_target_beyond_limit_stops_at_limit(self):
        self.run_for(1.0, yaw=3.0, pitch=-3.0)
        for got, want in zip(self.angles(), (1.4, -0.6)):
            self.assertAlmostEqual(got, want, places=9)
        self.assertEqual(self.driver.limits_rad(), {"yaw": [-1.4, 1.4], "pitch": [-0.6, 0.8]})

    def test_usd_signs_yaw_left_positive_pitch_up_negative_y(self):
        self.run_for(0.5, yaw=0.5, pitch=0.5)
        self.assertAlmostEqual(self.rotate(YAW, "xformOp:rotateZ"), math.degrees(0.5), places=3)
        self.assertAlmostEqual(self.rotate(PITCH, "xformOp:rotateY"), -math.degrees(0.5), places=3)

    def test_holds_after_250_ms_without_a_pose(self):
        self.run_for(0.2, yaw=0.5, pitch=0.0)
        self.now += 0.3
        before = self.angles()
        self.driver._tick(0.01)
        self.assertEqual(self.driver.state()["mode"], HOLD)
        self.assertEqual(self.angles(), before)

    def test_centres_slowly_after_2_s_without_a_link(self):
        self.run_for(0.5, yaw=1.0, pitch=0.0)
        self.watchdog.on_link(False)
        self.now += 2.1
        self.driver._tick(0.1)
        self.assertEqual(self.driver.state()["mode"], CENTER)
        self.assertAlmostEqual(math.degrees(1.0 - self.angles()[0]), 3.0, places=6)

    def test_close_with_center_returns_to_zero(self):
        self.run_for(0.5, yaw=0.3, pitch=0.2)
        self.driver.close(center=True)
        self.run_for(1.0)
        self.assertEqual(self.angles(), (0.0, 0.0))
        self.assertFalse(self.driver._closing)

    def test_starts_from_the_present_angles(self):
        self.stage.GetPrimAtPath(YAW).GetAttribute("xformOp:rotateZ").Set(20.0)
        driver = SimNeckDriver(self.stage, neck_cfg(), self.watchdog)
        driver.start(subscribe=False)
        self.assertAlmostEqual(driver.state()["yaw"], round(math.radians(20.0), 4))

    def test_angles_go_on_the_session_layer_only(self):
        self.run_for(0.5, yaw=0.5, pitch=0.5)
        root = self.stage.GetRootLayer().GetAttributeAtPath(YAW + ".xformOp:rotateZ")
        self.assertEqual(root.default, 0.0)
        self.assertIsNotNone(self.stage.GetSessionLayer().GetAttributeAtPath(YAW + ".xformOp:rotateZ"))

    def test_missing_neck_fails_clearly(self):
        driver = SimNeckDriver(self.stage, neck_cfg("/World/nothing"), self.watchdog)
        with self.assertRaisesRegex(RuntimeError, "create the neck Xforms first"):
            driver.start(subscribe=False)


class NeckKeyboardCheck(unittest.TestCase):
    def setUp(self):
        self.keys = NeckKeyboard(watchdog=None, limits={"yaw": (-1.4, 1.4), "pitch": (-0.6, 0.8)}, speed_deg_s=60.0)

    def test_left_and_up_are_positive_at_60_deg_per_s(self):
        cmd = self.keys.advance(0.5, left=1, up=1)
        self.assertTrue(cmd.armed)
        self.assertAlmostEqual(math.degrees(cmd.yaw), 30.0, places=6)
        self.assertAlmostEqual(math.degrees(cmd.pitch), 30.0, places=6)
        self.assertAlmostEqual(math.degrees(self.keys.advance(0.5, right=1).yaw), 0.0, places=6)

    def test_holding_past_a_limit_does_not_wind_up(self):
        self.keys.advance(10.0, left=1)
        self.assertEqual(self.keys.yaw, 1.4)
        self.keys.advance(0.1, right=1)
        self.assertLess(self.keys.yaw, 1.4)

    def test_home_returns_target_to_center_and_no_keys_keeps_it(self):
        self.keys.advance(1.0, left=1, down=1)
        self.assertEqual(self.keys.advance(0.01).yaw, self.keys.yaw)
        cmd = self.keys.advance(0.01, home=1)
        self.assertEqual((cmd.yaw, cmd.pitch), (0.0, 0.0))

    def test_entry_point_config_drives_the_scene_paths(self):
        stage = Usd.Stage.CreateInMemory()
        for path, add in ((YAW, "AddRotateZOp"), (PITCH, "AddRotateYOp")):
            getattr(UsdGeom.Xform.Define(stage, path), add)().Set(0.0)
        driver = SimNeckDriver(stage, neck.neck_config("/World/G1_Robot"), Watchdog(0.25, 2.0))
        driver.start(subscribe=False)
        self.assertEqual(driver.limits_rad(), {"yaw": [-1.4, 1.4], "pitch": [-0.6, 0.8]})


class NeckRos2Check(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.watchdog = Watchdog(0.25, 2.0, clock=lambda: self.now)
        self.ros = NeckRos2(self.watchdog, {"yaw": (-1.4, 1.4), "pitch": (-0.6, 0.8)},
                            link_timeout_s=0.25, clock=lambda: self.now)

    def test_joints_are_found_by_name_not_order(self):
        self.ros.on_message(["neck_pitch", "neck_yaw"], [0.2, 0.5])
        self.assertEqual(self.watchdog.decide(), (TRACK, {"yaw": 0.5, "pitch": 0.2}))

    def test_targets_past_the_limits_are_clamped(self):
        cmd = self.ros.on_message(["neck_yaw", "neck_pitch"], [3.0, -3.0])
        self.assertEqual((cmd.yaw, cmd.pitch), (1.4, -0.6))
        self.assertEqual(self.watchdog.decide(), (TRACK, {"yaw": 1.4, "pitch": -0.6}))

    def test_bad_messages_are_ignored(self):
        for names, positions in ((["neck_yaw"], [0.5]),                         # pitch missing
                                 (["neck_yaw", "neck_pitch"], [float("nan"), 0.2]),
                                 (["neck_yaw", "neck_pitch"], [0.5])):           # too few positions
            self.assertIsNone(self.ros.on_message(names, positions))
        self.assertEqual(self.watchdog.decide(), (HOLD, None))

    def test_silence_holds_then_centres_and_a_new_message_resumes(self):
        self.ros.on_message(["neck_yaw", "neck_pitch"], [0.5, 0.2])
        self.now = 0.3
        self.ros.check_link()
        self.assertEqual(self.watchdog.decide(), (HOLD, None))
        self.now = 2.4
        self.ros.check_link()
        self.assertEqual(self.watchdog.decide(), (CENTER, None))
        self.ros.on_message(["neck_yaw", "neck_pitch"], [0.1, 0.0])
        self.assertEqual(self.watchdog.decide(), (TRACK, {"yaw": 0.1, "pitch": 0.0}))

    def test_state_is_not_reported_without_a_state_source(self):
        self.assertFalse(self.ros.state_due())

    def test_state_is_reported_every_50_ms(self):
        ros = NeckRos2(self.watchdog, {"yaw": (-1.4, 1.4), "pitch": (-0.6, 0.8)},
                       link_timeout_s=0.25, clock=lambda: self.now, state=lambda: {})
        self.assertTrue(ros.state_due())
        self.now = 0.03
        self.assertFalse(ros.state_due())
        self.now = 0.06
        self.assertTrue(ros.state_due())

if __name__ == "__main__":
    unittest.main()
