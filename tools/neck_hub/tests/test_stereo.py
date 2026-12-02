"""Stereo geometry. Run: cd tools/neck_hub && python3 -m unittest discover tests

The numbers are this robot's ZED Mini (SN15153884) at 720p. stereo.py was
also checked against OpenCV's stereoRectify / projectPoints /
initUndistortRectifyMap (agreement to 1e-14 and 2e-5 px); these tests keep
the properties that matter without needing OpenCV here.
"""

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from neck_server import stereo  # noqa: E402

LEFT = {"fx": 771.115, "fy": 771.045, "cx": 639.395, "cy": 351.4875,
        "k": [-0.0316433, 0.0150756, -0.00467394, 0.00181419]}
RIGHT = {"fx": 773.525, "fy": 773.695, "cx": 636.455, "cy": 360.313,
         "k": [-0.0324545, 0.0237805, -0.0215984, 0.0142064]}
STEREO = {"baseline": 63.0051, "ty": 0.0633816, "tz": 0.00219606,
          "rx": -0.00267077, "cv": 0.00539968, "rz": -6.15978e-05}
CALIB = {"left": LEFT, "right": RIGHT, "stereo": STEREO, "serial": "15153884"}
VIDEO = {"width": 2560, "height": 720, "fps": 60, "mode": "hd720_60", "calib": CALIB}


def apply(m, v):
    return [sum(m[3 * i + k] * v[k] for k in range(3)) for i in range(3)]


def to_pixel(eye, ray):
    """What the Quest shader does: rectified ray -> raw pixel in that eye."""
    r = apply(eye["M"], [ray[0], ray[1], 1.0])
    x, y = stereo.distort(r[0] / r[2], r[1] / r[2], eye["D"])
    k = eye["K"]
    return k[0] * x + k[2], k[1] * y + k[3]


class Geometry(unittest.TestCase):
    def test_distort_roundtrip(self):
        for x, y in [(0.0, 0.0), (0.8, 0.45), (-0.6, 0.3), (0.2, -0.5)]:
            xd, yd = stereo.distort(x, y, LEFT["k"])
            xu, yu = stereo.undistort(xd, yd, LEFT["k"])
            self.assertAlmostEqual(xu, x, places=12)
            self.assertAlmostEqual(yu, y, places=12)

    def test_rodrigues_roundtrip(self):
        v = [0.01, -0.2, 0.05]
        back = stereo.rotation_vector(stereo.rodrigues(v))
        for a, b in zip(v, back):
            self.assertAlmostEqual(a, b, places=12)

    def test_rectified_eyes_agree_on_rows(self):
        """A far-away point lands in the same row in both rectified eyes."""
        r = stereo.rodrigues([STEREO["rx"], STEREO["cv"], STEREO["rz"]])
        r1, r2 = stereo.rectify_rotations([STEREO["rx"], STEREO["cv"], STEREO["rz"]],
                                          [STEREO["baseline"], STEREO["ty"], STEREO["tz"]])
        for d in ([0, 0, 1], [0.5, 0.3, 1], [-0.7, -0.4, 1]):
            a = apply(r1, d)
            b = apply(r2, apply(r, d))
            self.assertAlmostEqual(a[1] / a[2], b[1] / b[2], places=12)

    def test_build_uses_calibration(self):
        g = stereo.build(VIDEO)
        self.assertIsNotNone(g["rect"])
        self.assertEqual(g["size"], [2560, 720])
        self.assertEqual(g["eye"], [1280, 720])
        self.assertEqual(g["rect"]["right"]["x0"], 1280)
        # the true view of this camera, not the old 85 x 54 guess
        self.assertAlmostEqual(g["fov"][0], 80.4, delta=0.3)
        self.assertAlmostEqual(g["fov"][1], 49.6, delta=0.3)

    def test_window_stays_inside_both_raw_images(self):
        g = stereo.build(VIDEO)
        xl, xr, yt, yb = g["rect"]["ext"]
        for side in ("left", "right"):
            eye = g["rect"][side]
            for i in range(21):
                f = i / 20.0
                for ray in ((xl, yt + f * (yb - yt)), (xr, yt + f * (yb - yt)),
                            (xl + f * (xr - xl), yt), (xl + f * (xr - xl), yb)):
                    u, v = to_pixel(eye, ray)
                    self.assertGreaterEqual(u, -0.5 - 1e-6)
                    self.assertLessEqual(u, 1279.5 + 1e-6)
                    self.assertGreaterEqual(v, -0.5 - 1e-6)
                    self.assertLessEqual(v, 719.5 + 1e-6)

    def test_raw_eyes_are_misaligned(self):
        """Why this exists: shown raw, the eyes disagree by ~0.8 degrees."""
        self.assertGreater(abs(stereo.vertical_mismatch_deg(CALIB, 1280, 720)), 0.5)

    def test_scaled_mode(self):
        s = 0.75   # 2560x720 scaled to 1920x540 on the robot
        sc = lambda e: {"fx": e["fx"] * s, "fy": e["fy"] * s, "cx": (e["cx"] + .5) * s - .5,  # noqa: E731
                        "cy": (e["cy"] + .5) * s - .5, "k": e["k"]}
        g = stereo.build({"width": 1920, "height": 540,
                          "calib": {"left": sc(LEFT), "right": sc(RIGHT), "stereo": STEREO}})
        self.assertAlmostEqual(g["fov"][0], 80.4, delta=0.3)   # same view, fewer pixels

    def test_no_calibration_falls_back(self):
        g = stereo.build({"width": 1344, "height": 376})
        self.assertIsNone(g["rect"])
        self.assertAlmostEqual(g["fov"][0], 82.1, delta=0.2)
        g = stereo.build({"width": 2560, "height": 720, "fov": [70, 40]})
        self.assertAlmostEqual(g["fov"][0], 70, delta=0.2)
        g = stereo.build(None)
        self.assertEqual(g["size"], [2560, 720])

    def test_bad_calibration_ignored(self):
        bad = {"left": LEFT, "right": {"fx": "x"}, "stereo": STEREO}
        g = stereo.build({"width": 2560, "height": 720, "calib": bad})
        self.assertIsNone(g["rect"])
        self.assertTrue(math.isfinite(g["fov"][0]))


if __name__ == "__main__":
    unittest.main()
