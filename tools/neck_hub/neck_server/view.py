"""Headset view settings: how the Quest page shows the stereo picture.

Changed live from the bring-up UI's Neck window (and, for eye spacing and
vertical alignment, from the Quest controllers). Kept in view.json in the state folder (NECK_STATE_DIR)
so they survive restarts. Nothing here can move the neck.

  placement     "camera": the picture sits where the camera actually points
                (from the neck's reported angle), so it stays still in the
                world while the neck catches up with your head.
                "head": the picture is glued to your face (the old behavior).
  rectify       use the robot's factory calibration to undistort the lenses
                and line the two eyes up exactly
  sync_ms       how far back in the neck's position history to look, to match
                the moment each video frame was taken (video is slower than
                the position reports)
  spacing_deg   moves the two eyes' pictures apart (+) or together (-):
                + pushes everything farther, - brings it closer
  vertical_deg  nudges the right eye up (+) / down (-) against the left
  zoom          1.0 = true size (angles in the headset match the camera)
  swap          left/right eye swapped (diagnostic)
  mono          left eye's picture to both eyes (flat, for comparison)
"""

import json
import logging
import math
import pathlib

log = logging.getLogger("neck.view")

DEFAULTS = {"placement": "camera", "rectify": True, "sync_ms": 60, "spacing_deg": 0.0,
            "vertical_deg": 0.0, "zoom": 1.0, "swap": False, "mono": False}
RANGES = {"sync_ms": (0, 300), "spacing_deg": (-3.0, 3.0),
          "vertical_deg": (-1.5, 1.5), "zoom": (0.6, 1.5)}
CHOICES = {"placement": ("camera", "head")}


def clean(changes):
    """Validate a partial update. Returns (good_changes, error)."""
    if not isinstance(changes, dict):
        return {}, "view settings must be an object"
    out = {}
    for k, v in changes.items():
        if k not in DEFAULTS:
            return {}, f"unknown view setting '{k}'"
        if k in CHOICES:
            if v not in CHOICES[k]:
                return {}, f"{k} must be one of {', '.join(CHOICES[k])}"
            out[k] = v
        elif isinstance(DEFAULTS[k], bool):
            out[k] = bool(v)
        else:
            try:
                f = float(v)
            except (TypeError, ValueError):
                return {}, f"{k} must be a number"
            if not math.isfinite(f):
                return {}, f"{k} must be a finite number"
            lo, hi = RANGES[k]
            f = max(lo, min(hi, f))
            out[k] = int(round(f)) if isinstance(DEFAULTS[k], int) else round(f, 3)
    return out, ""


class ViewSettings:
    def __init__(self, path):
        self.path = pathlib.Path(path)
        self.values = dict(DEFAULTS)
        try:
            saved, err = clean(json.loads(self.path.read_text()))
            if err:
                log.warning("ignoring %s: %s", self.path, err)
            else:
                self.values.update(saved)
        except FileNotFoundError:
            pass
        except (OSError, ValueError) as e:
            log.warning("could not read %s: %s", self.path, e)

    def update(self, changes):
        good, err = clean(changes)
        if err:
            return False, err
        self.values.update(good)
        return True, ""

    def reset(self):
        self.values = dict(DEFAULTS)

    def save(self):
        try:
            self.path.write_text(json.dumps(self.values, indent=1) + "\n")
        except OSError as e:
            log.warning("could not save %s: %s", self.path, e)
