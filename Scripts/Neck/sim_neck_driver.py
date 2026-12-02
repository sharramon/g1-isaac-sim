"""Turns the sim neck's two USD Xforms the way neck_agent turns the two Dynamixels.

Mirrors AICPS/G1_teleoperation_robot, branch developer, neck/neck_agent/neck_driver.py:
same Axis / _goal / _sent / _tick / _write_goals structure and the same watchdog rule.
Only the hardware side differs:

  robot                                  sim
  servo ticks (4096 per turn)            rotate-op degrees
  Axis.center / min / max in ticks       center 0, min / max given in radians
  direction flips an axis                direction flips an axis (pitch is -1: +Y tips the camera down)
  100 Hz thread, fixed period            Isaac Sim update event, that frame's dt
  _write_goals: Sync Write over U2D2     _write_goals: set the rotate ops on the session layer

cfg has the shape of the robot's config.yaml "neck" section, e.g.:

  {"max_speed_deg_s": 300, "center_speed_deg_s": 30,
   "axes": {"yaw":   {"path": ".../neck_yaw",   "op": "xformOp:rotateZ", "min": -1.4, "max": 1.4, "direction": 1},
            "pitch": {"path": ".../neck_pitch", "op": "xformOp:rotateY", "min": -0.6, "max": 0.8, "direction": -1}}}
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional

from pxr import Usd, UsdGeom

from .watchdog import CENTER, HOLD, TRACK


@dataclass
class Axis:
    name: str
    path: str
    op: str
    min: float             # radians, from the neck's center
    max: float
    direction: int = 1
    center: float = 0.0    # rotate-op degrees at the neck's center

    @classmethod
    def from_cfg(cls, name: str, d: dict) -> "Axis":
        # Build one axis from its cfg entry; reject limits that don't contain the center.
        ax = cls(name, d["path"], d["op"], float(d["min"]), float(d["max"]), int(d.get("direction", 1)))
        if not ax.min <= 0.0 <= ax.max:
            raise ValueError(f"neck.axes.{name}: min {ax.min} and max {ax.max} must contain 0")
        if ax.direction not in (1, -1):
            raise ValueError(f"neck.axes.{name}: direction must be 1 or -1")
        return ax

    def rad_to_value(self, rad: float) -> float:
        # Radians (robot convention) -> rotate-op degrees, clamped to the limits (robot: rad_to_tick).
        rad = min(max(rad, self.min), self.max)
        return self.center + self.direction * math.degrees(rad)

    def value_to_rad(self, value: float) -> float:
        # Rotate-op degrees -> radians (robot: tick_to_rad).
        return self.direction * math.radians(value - self.center)

    def limits_rad(self) -> list:
        # [min, max] in radians, as the robot reports them in its hello.
        return [round(self.min, 4), round(self.max, 4)]


class SimNeckDriver:
    """Control loop of the robot's _DriverBase, with USD as the hardware."""

    def __init__(self, stage, cfg: dict, watchdog):
        # Same fields as the robot's driver; speeds are in rotate-op degrees per second.
        self._stage = stage
        self._cfg = cfg
        self._watchdog = watchdog
        self.axes = [Axis.from_cfg(n, cfg["axes"][n]) for n in ("yaw", "pitch")]
        self._track_speed = float(cfg.get("max_speed_deg_s", 300))
        self._center_speed = float(cfg.get("center_speed_deg_s", 30))
        self._goal: Dict[str, float] = {}
        self._sent: Dict[str, float] = {}
        self._attrs: Dict[str, Usd.Attribute] = {}
        self._mode = HOLD
        self._closing = False
        self._subscription = None

    # The hardware side (robot: Dynamixel reads and writes).

    def _open(self) -> Dict[str, float]:
        # Find each rotate op once and return its present value (robot: open the port, read positions).
        present = {}
        for ax in self.axes:
            prim = self._stage.GetPrimAtPath(ax.path)
            if not prim.IsValid():
                raise RuntimeError(f"No prim at {ax.path}: create the neck Xforms first")
            order = [str(op) for op in (UsdGeom.Xformable(prim).GetXformOpOrderAttr().Get() or [])]
            if ax.op not in order:
                raise RuntimeError(f"{ax.path} has no {ax.op} in its xformOpOrder")
            self._attrs[ax.name] = prim.GetAttribute(ax.op)
            present[ax.name] = float(self._attrs[ax.name].Get() or 0.0)
        return present

    def _write_goals(self, values: Dict[str, float]) -> bool:
        # Set the rotate ops on the session layer, so saving the scene never stores a turned neck.
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            for name, value in values.items():
                self._attrs[name].Set(value)
        return True

    # --- lifecycle --------------------------------------------------------

    def start(self, subscribe: bool = True) -> None:
        # Start from where the neck already is, so nothing jumps; then tick on every app update.
        present = self._open()
        self._goal = dict(present)
        self._sent = dict(present)
        self._closing = False
        if subscribe:
            import omni.kit.app

            self._subscription = (
                omni.kit.app.get_app().get_update_event_stream()
                .create_subscription_to_pop(self._on_update, name="sim_neck_driver")
            )

    def close(self, center: bool = True) -> None:
        # Stop ticking. With center, ask the watchdog to center and stop once the neck is there.
        if center:
            self._watchdog.request_center()
            self._closing = True
        else:
            self._subscription = None

    # --- reporting --------------------------------------------------------

    def limits_rad(self) -> Dict[str, list]:
        # Limits per axis in radians (robot: sent in the hello).
        return {ax.name: ax.limits_rad() for ax in self.axes}

    def state(self) -> dict:
        # Mode and goal angles in radians (robot: the neck_state report, minus temperatures and errors).
        s = {"mode": self._mode, "goal": {}}
        for ax in self.axes:
            s[ax.name] = round(ax.value_to_rad(self._sent.get(ax.name, ax.center)), 4)
            s["goal"][ax.name] = round(ax.value_to_rad(self._goal.get(ax.name, ax.center)), 4)
        return s

    # --- control loop -----------------------------------------------------

    def _on_update(self, event) -> None:
        # Update callback: one tick with this frame's dt; stop on an error instead of failing every frame.
        try:
            self._tick(event.payload["dt"])
        except Exception as error:
            import carb

            self._subscription = None
            carb.log_error(f"Sim neck driver stopped: {error}")

    def _tick(self, period: float) -> None:
        # Robot's _tick: ask the watchdog, move each goal at most speed * period toward its target, write if changed.
        if not period > 0:
            return
        mode, target = self._watchdog.decide()
        speed = self._center_speed if mode == CENTER else self._track_speed
        max_step = speed * period
        goals = {}
        for ax in self.axes:
            cur = self._goal[ax.name]
            if mode == TRACK:
                want = ax.rad_to_value(target[ax.name])
            elif mode == CENTER:
                want = float(ax.center)
            else:
                want = cur
            goals[ax.name] = cur + max(-max_step, min(max_step, want - cur))
        self._goal = goals

        if goals != self._sent and self._write_goals(goals):
            self._sent = dict(goals)
        self._mode = mode

        if self._closing and all(abs(self._goal[ax.name] - ax.center) < 1e-6 for ax in self.axes):
            self._subscription = None
            self._closing = False
