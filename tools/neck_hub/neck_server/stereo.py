"""Stereo geometry for the headset: lens correction and eye alignment.

The ZED Mini's video is raw. Each eye has its own lens distortion and its own
optical center, and the two cameras are rotated very slightly against each
other (this camera, SN15153884 at 720p: the eyes' centers sit 8.8 px apart
vertically, about 0.65 degrees). Shown as-is, the two eyes disagree on
vertical position. The brain can fuse that only with strain, and it makes the
picture feel "3D but not quite".

The robot reads its factory calibration (the ZED .conf file) and sends the
numbers for the current video mode in its hello. From them this module works
out what the Quest's shader needs to show a *rectified* pair. Rectified means
both eyes are undistorted and turned to look exactly parallel, so a point
straight ahead sits in the same row in both eyes. It also gives the field of
view, so the picture appears exactly as wide as the camera sees.

Conventions (OpenCV): camera x right, y down, z forward; a "ray" (x, y) means
the direction (x, y, 1). Matrices are row-major lists of 9.

Output of build(), sent to the Quest as the `video` ctrl message:

  size  [W, H]         full side-by-side frame
  eye   [w, h]         one eye
  fov   [h, v]         degrees, of the corrected picture (or the plain one)
  rect  {ext, left, right} or None    lens-corrected, aligned eyes
  plain {ext, left, right}            no correction: a centered pinhole, for A/B
  ext   [x_left, x_right, y_top, y_bottom]   window shown, in ray units (y down)
  left/right  {x0, M, K, D}
        x0  where this eye starts in the frame (pixels)
        M   rectified ray -> raw camera ray (3x3, row-major)
        K   [fx, fy, cx, cy] raw pixels (pixel centers at integers)
        D   [k1, k2, k3, k4] radial, OpenCV rational model:
            (1 + k1 r2 + k2 r4 + k3 r6) / (1 + k4 r2)
"""

import math

# Per-eye field of view (h, v degrees) by eye width, for a robot that sends no
# calibration. From this ZED Mini's factory calibration: 720p (and 720p
# scaled down) 79.4 x 50.1, VGA 82.1 x 52.0, 1080p is a crop: 63.8 x 38.6.
FALLBACK_FOV = {1280: (79.4, 50.1), 960: (79.4, 50.1), 672: (82.1, 52.0),
                1920: (63.8, 38.6), 2208: (71.2, 43.9)}
DEFAULT_FOV = (79.4, 50.1)

_EDGE_SAMPLES = 41


# ------------------------------------------------------------ small linear algebra
def _mul(a, b):
    return [sum(a[3 * i + k] * b[3 * k + j] for k in range(3)) for i in range(3) for j in range(3)]


def _t(a):
    return [a[3 * j + i] for i in range(3) for j in range(3)]


def _apply(m, v):
    return [m[3 * i] * v[0] + m[3 * i + 1] * v[1] + m[3 * i + 2] * v[2] for i in range(3)]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _norm(v):
    return math.sqrt(sum(x * x for x in v))


def rodrigues(v):
    """Rotation vector -> rotation matrix."""
    th = _norm(v)
    if th < 1e-12:
        return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    x, y, z = (c / th for c in v)
    c, s, C = math.cos(th), math.sin(th), 1.0 - math.cos(th)
    return [c + x * x * C, x * y * C - z * s, x * z * C + y * s,
            y * x * C + z * s, c + y * y * C, y * z * C - x * s,
            z * x * C - y * s, z * y * C + x * s, c + z * z * C]


def rotation_vector(m):
    """Rotation matrix -> rotation vector (angles well below pi)."""
    cos_th = max(-1.0, min(1.0, (m[0] + m[4] + m[8] - 1.0) / 2.0))
    th = math.acos(cos_th)
    if th < 1e-12:
        return [0.0, 0.0, 0.0]
    k = th / (2.0 * math.sin(th))
    return [k * (m[7] - m[5]), k * (m[2] - m[6]), k * (m[3] - m[1])]


# ----------------------------------------------------------------- lens model
def distort(x, y, d):
    r2 = x * x + y * y
    f = (1.0 + r2 * (d[0] + r2 * (d[1] + r2 * d[2]))) / (1.0 + d[3] * r2)
    return x * f, y * f


def undistort(xd, yd, d, iters=20):
    x, y = xd, yd
    for _ in range(iters):
        r2 = x * x + y * y
        f = (1.0 + r2 * (d[0] + r2 * (d[1] + r2 * d[2]))) / (1.0 + d[3] * r2)
        x, y = xd / f, yd / f
    return x, y


# ------------------------------------------------------------- rectification
def rectify_rotations(rvec, t):
    """Bouguet's method, as OpenCV's stereoRectify: rotate each camera half of
    the way toward the other, then both together so the baseline lies along x.
    rvec, t = the right camera relative to the left (X_r = R X_l + t).
    Returns (R1, R2): raw left/right camera -> rectified."""
    om = [-0.5 * c for c in rotation_vector(rodrigues(rvec))]
    r_r = rodrigues(om)
    tt = _apply(r_r, t)
    idx = 0 if abs(tt[0]) > abs(tt[1]) else 1
    c = tt[idx]
    uu = [0.0, 0.0, 0.0]
    uu[idx] = 1.0 if c > 0 else -1.0
    ww = _cross(tt, uu)
    nw = _norm(ww)
    if nw > 0:
        ang = math.acos(min(1.0, abs(c) / _norm(tt)))
        ww = [w * ang / nw for w in ww]
    w_r = rodrigues(ww)
    return _mul(w_r, _t(r_r)), _mul(w_r, r_r)


def _edge_bounds(eye, w, h, rot):
    """The window (in rectified ray units) that this eye's raw image covers
    on every side: [x_left, x_right, y_top, y_bottom], innermost per side."""
    fx, fy, cx, cy = eye["fx"], eye["fy"], eye["cx"], eye["cy"]
    d = eye["k"]

    def ray(u, v):
        x, y = undistort((u - cx) / fx, (v - cy) / fy, d)
        p = _apply(rot, [x, y, 1.0])
        return p[0] / p[2], p[1] / p[2]

    n = _EDGE_SAMPLES
    us = [-0.5 + (w * i) / (n - 1) for i in range(n)]
    vs = [-0.5 + (h * i) / (n - 1) for i in range(n)]
    left = max(ray(-0.5, v)[0] for v in vs)
    right = min(ray(w - 0.5, v)[0] for v in vs)
    top = max(ray(u, -0.5)[1] for u in us)
    bottom = min(ray(u, h - 0.5)[1] for u in us)
    return [left, right, top, bottom]


def _fov(ext):
    return [round(math.degrees(math.atan(-ext[0]) + math.atan(ext[1])), 1),
            round(math.degrees(math.atan(-ext[2]) + math.atan(ext[3])), 1)]


def _plain(eye_wh, hfov_deg):
    """No correction: each eye a centered pinhole with the given field of view."""
    w, h = eye_wh
    tx = math.tan(math.radians(hfov_deg) / 2.0)
    f = (w / 2.0) / tx
    ty = (h / 2.0) / f
    ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    k = [f, f, w / 2.0 - 0.5, h / 2.0 - 0.5]
    eye = lambda x0: {"x0": x0, "M": ident, "K": k, "D": [0.0, 0.0, 0.0, 0.0]}  # noqa: E731
    return {"ext": [-tx, tx, -ty, ty], "left": eye(0), "right": eye(w)}


def _calib_ok(c):
    try:
        for side in ("left", "right"):
            e = c[side]
            vals = [e["fx"], e["fy"], e["cx"], e["cy"], *e["k"]]
            if len(e["k"]) != 4 or not all(isinstance(v, (int, float)) and math.isfinite(v)
                                           for v in vals) or e["fx"] <= 0 or e["fy"] <= 0:
                return False
        s = c["stereo"]
        return all(isinstance(s[k], (int, float)) and math.isfinite(s[k])
                   for k in ("baseline", "ty", "tz", "rx", "cv", "rz"))
    except (KeyError, TypeError):
        return False


def rectified(calib, w, h):
    """The corrected geometry, or None if the calibration is unusable."""
    if not _calib_ok(calib):
        return None
    s = calib["stereo"]
    # As Stereolabs' own OpenCV sample: R = Rodrigues(RX, CV, RZ), T = (Baseline, TY, TZ).
    r1, r2 = rectify_rotations([s["rx"], s["cv"], s["rz"]], [s["baseline"], s["ty"], s["tz"]])
    a = _edge_bounds(calib["left"], w, h, r1)
    b = _edge_bounds(calib["right"], w, h, r2)
    # inset half a pixel: the edges are sampled, not solved exactly
    m = 0.5 / min(calib["left"]["fx"], calib["right"]["fx"])
    ext = [max(a[0], b[0]) + m, min(a[1], b[1]) - m, max(a[2], b[2]) + m, min(a[3], b[3]) - m]
    if not (ext[0] < 0 < ext[1] and ext[2] < 0 < ext[3]):
        return None

    def eye(e, rot, x0):
        return {"x0": x0, "M": [round(v, 9) for v in _t(rot)],
                "K": [e["fx"], e["fy"], e["cx"], e["cy"]], "D": list(e["k"])}

    return {"ext": [round(v, 6) for v in ext],
            "left": eye(calib["left"], r1, 0), "right": eye(calib["right"], r2, w)}


def build(video):
    """The robot hello's `video` -> what the Quest renderer needs (see top)."""
    video = video or {}
    try:
        W, H = int(video["width"]), int(video["height"])
    except (KeyError, TypeError, ValueError):
        W, H = 2560, 720
    w = W // 2
    fov = video.get("fov")
    if not (isinstance(fov, (list, tuple)) and len(fov) == 2 and
            all(isinstance(v, (int, float)) and 10 < v < 170 for v in fov)):
        fov = FALLBACK_FOV.get(w, DEFAULT_FOV)
    calib = video.get("calib")
    rect = rectified(calib, w, H) if calib else None
    plain_hfov = fov[0]
    if rect:
        # same focal length as the corrected picture, so A/B keeps the scale
        f = (calib["left"]["fy"] + calib["right"]["fy"]) / 2.0
        plain_hfov = math.degrees(2 * math.atan((w / 2.0) / f))
    out = {
        "size": [W, H], "eye": [w, H], "fps": video.get("fps"),
        "mode": video.get("mode"), "label": video.get("label"),
        "serial": calib.get("serial") if isinstance(calib, dict) else None,
        "rect": rect,
        "plain": _plain([w, H], plain_hfov),
    }
    out["fov"] = _fov(rect["ext"]) if rect else _fov(out["plain"]["ext"])
    return out


def vertical_mismatch_deg(calib, w, h):
    """How far apart vertically (degrees) the two raw eyes show a far-away
    point straight ahead, when displayed without correction. For the docs and
    the UI's Details."""
    if not _calib_ok(calib):
        return None
    s = calib["stereo"]
    r = rodrigues([s["rx"], s["cv"], s["rz"]])
    d = [0.0, 0.0, 1.0]
    res = []
    for e, ray in ((calib["left"], d), (calib["right"], _apply(r, d))):
        x, y = distort(ray[0] / ray[2], ray[1] / ray[2], e["k"])
        v = e["fy"] * y + e["cy"]
        res.append(math.degrees(math.atan((v - (h / 2.0 - 0.5)) / e["fy"])))
    return round(res[1] - res[0], 3)
