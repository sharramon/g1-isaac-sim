"""Session hub: who is connected, the arming rules, and the disarm rules.

One robot, one Quest, any number of desktop viewers. The pose gate decides
what a pose becomes; this module decides whether the gate may be armed and
when it must drop out:

  * no Quest heartbeat for quest_heartbeat ms (Quest source only)
  * the Quest or the robot disconnects
  * the robot stops reporting, or reports a servo hardware error
  * the operator disarms / centers / stops

The robot runs its own watchdog as well, for the case where this PC hangs.

It also relays the robot's map (map_blocks.py): it keeps the newest copy of
every mesh block, so a Quest that connects late gets the whole map, and sends
the Quest only as fast as its link drains.

It also feeds the Quest what it needs to draw the picture well: the stereo
geometry of the current video mode (stereo.py), the view settings (view.py)
and the neck's real angle (`cam`, 20 Hz), so the picture can be placed where
the camera actually points. And it switches the robot's video mode.
"""

import asyncio
import collections
import json
import logging
import math
import time

from . import map_blocks, stereo
from .config import STATE_DIR
from .media_relay import Relay
from .peers import ClientPeer, RobotPeer
from .pose_gate import PoseGate
from .telemetry import Telemetry
from .view import ViewSettings

log = logging.getLogger("neck.session")

VIDEO_SWITCH_TIMEOUT_S = 20      # a requested video mode must be back by then


def wall_ms():
    return time.time() * 1000.0


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Hub:
    def __init__(self, cfg, cert_sha256):
        self.cfg = cfg
        self.cert_sha256 = cert_sha256
        self.started = time.time()
        self.relay = Relay(cfg.relay)
        self.gate = PoseGate(cfg.gate, cfg.timeouts["pose_stale"])
        self.telemetry = Telemetry(self)
        self.robot = None
        self.quest = None
        self.viewers = set()
        self.last_error = ""
        self.disarm_reason = ""
        self.events = collections.deque(maxlen=60)
        self._tasks = []
        self.view = ViewSettings(STATE_DIR / "view.json")
        self.geometry = stereo.build(None)   # replaced when the robot says what it sends
        self.video_switch = None             # {"mode", "label", "t"} while a switch is pending
        self._save_handle = None
        self.map = map_blocks.MapCache()     # newest copy of every block the robot sent
        self.map_out = None                  # what the Quest still needs: key -> record, in order
        self.map_n = {"rx_bytes": 0, "tx_bytes": 0, "bad": 0}

    # ------------------------------------------------------------ events
    def event(self, msg, error=False):
        (log.warning if error else log.info)(msg)
        self.events.append([round(time.time(), 2), msg])
        if error:
            self.last_error = msg

    def start_tasks(self):
        self._tasks = [asyncio.ensure_future(self._watchdog()),
                       asyncio.ensure_future(self._manual_loop()),
                       asyncio.ensure_future(self._map_sender()),
                       asyncio.ensure_future(self.telemetry.run())]

    async def shutdown(self):
        """Leave the neck somewhere safe: disarm, center, say goodbye."""
        self.disarm("neck_server is shutting down")
        if self.robot:
            self.robot.send_ctrl({"t": "center"})
        for t in self._tasks:
            t.cancel()
        if self._save_handle:
            self._save_handle.cancel()
            self.view.save()
        for p in [self.robot, self.quest, *self.viewers]:
            if p:
                await p.signal({"type": "bye"})
                await p.close()

    # ------------------------------------------------------------- peers
    async def add_peer(self, role, ws, hello):
        if role == "robot":
            if self.robot:
                await self.drop_peer(self.robot, "replaced by a new robot connection")
            self.robot = RobotPeer(self, ws, hello)
            if not self.gate.set_limits(hello.get("limits")):
                self.event("The robot connected without usable neck limits: arming is "
                           "blocked until it reports them.", error=True)
            self.event(f"Robot connected (commit {hello.get('commit', '?')}, "
                       f"limits {hello.get('limits')}).")
            self._on_robot_video(hello.get("video") or {})
            return self.robot
        peer = ClientPeer(self, ws, hello, role)
        if role == "quest":
            if self.quest:
                await self.drop_peer(self.quest, "replaced by a new Quest connection")
            self.quest = peer
            self.event("Quest connected.")
        else:
            self.viewers.add(peer)
        await peer.start()
        return peer

    async def drop_peer(self, peer, why=""):
        if peer is self.robot:
            self.robot = None
            self.relay.detach()
            self.gate.limits = None
            self.disarm("the robot disconnected")
            self.event(f"Robot disconnected ({why}).")
        elif peer is self.quest:
            self.quest = None
            self.map_out = None
            self.gate.head = None
            if self.gate.source == "quest":
                self.disarm("the Quest disconnected")
            self.event(f"Quest disconnected ({why}).")
        else:
            self.viewers.discard(peer)
        await peer.close()

    # -------------------------------------------------------- robot ctrl
    def on_robot_ctrl(self, peer, data):
        try:
            msg = json.loads(data)
            t = msg.get("t")
        except (ValueError, AttributeError, TypeError):
            return
        if t == "neck_state":
            peer.state, peer.state_t = msg, time.monotonic()
            errs = msg.get("hw_error") or {}
            if self.gate.armed and any(errs.values()):
                self.disarm(f"the robot reports a servo hardware error {errs}", error=True)
            self._send_cam(peer, msg)
        elif t == "pong":
            self.telemetry.on_pong(peer, msg, msg.get("robot_ts"))
        elif t == "video_error":
            self.video_switch = None
            self.event(f"The robot refused the video change: {msg.get('msg')}", error=True)

    # ------------------------------------------------------ video & view
    def _on_robot_video(self, video):
        """A robot (re)connected: rebuild the headset geometry for what it sends."""
        self.geometry = stereo.build(video)
        g = self.geometry
        corrected = (f"lens correction from factory calibration (SN {g['serial']})"
                     if g["rect"] else "no factory calibration from the robot")
        self.event(f"Video: {video.get('label') or video.get('mode') or '?'} — "
                   f"{video.get('width')}×{video.get('height')} @ {video.get('fps')} fps, "
                   f"view {g['fov'][0]}°×{g['fov'][1]}°, {corrected}.")
        if video.get("error"):
            self.event(f"Video mode problem on the robot: {video['error']}", error=True)
        sw = self.video_switch
        if sw and video.get("mode") == sw["mode"]:
            self.event(f"Video switched to {sw['label']}.")
            self.video_switch = None
        elif sw and video.get("error"):
            self.video_switch = None
        self._send_video()

    def _send_video(self):
        if self.quest:
            self.quest.send_ctrl({"t": "video", **self.geometry})

    def _send_view(self):
        if self.quest:
            self.quest.send_ctrl({"t": "view", **self.view.values})

    def on_quest_open(self, peer):
        """The Quest's ctrl channel opened: tell it how to draw."""
        if peer is self.quest:
            self._send_video()
            self._send_view()

    def _send_cam(self, robot, st):
        """Forward where the camera points, as the Quest should place the
        picture: the neck's angle plus the recenter offset, timestamped on the
        Quest's clock when both clock offsets are known."""
        q = self.quest
        if not q:
            return
        if robot.hello.get("motors", True):
            try:
                yaw, pitch = float(st["yaw"]), float(st["pitch"])
            except (KeyError, TypeError, ValueError):
                return
        else:
            yaw = pitch = 0.0          # video-only run: the camera does not move
        ts = st.get("ts")
        ts_q = None
        if isinstance(ts, (int, float)) and robot.clock_offset_ms is not None \
                and q.clock_offset_ms is not None:
            ts_q = round(float(ts) - robot.clock_offset_ms + q.clock_offset_ms, 1)
        q.send_ctrl({"t": "cam", "ts": ts_q, "yaw": round(_wrap(yaw + self.gate.yaw_offset), 5),
                     "pitch": round(pitch, 5)})

    def set_video_mode(self, name):
        r = self.robot
        if not r or not r.ready:
            return False, "The robot isn't connected."
        video = r.hello.get("video") or {}
        modes = {m.get("name"): m.get("label") or m.get("name")
                 for m in video.get("modes") or [] if isinstance(m, dict)}
        if not modes:
            return False, ("The robot's software can't switch video modes yet. Update it "
                           "(on the robot: neck/scripts/build.sh).")
        if name not in modes:
            return False, f"Unknown video mode '{name}'."
        if name == video.get("mode"):
            return True, ""
        if self.video_switch:
            return False, f"Already switching to {self.video_switch['label']}."
        self.disarm("the video mode is changing")
        if not r.send_ctrl({"t": "video", "mode": name}):
            return False, "The robot isn't connected."
        self.video_switch = {"mode": name, "label": modes[name], "t": time.monotonic()}
        self.event(f"Switching video to {modes[name]}: the picture pauses for a moment, "
                   "and the neck must be armed again afterwards.")
        return True, ""

    def set_view(self, changes, source="ui"):
        ok, err = self.view.update(changes)
        if not ok:
            return False, err
        if source != "quest":          # the Quest already shows its own change
            self._send_view()
        self._save_view_soon()
        return True, ""

    def reset_view(self):
        self.view.reset()
        self._send_view()
        self._save_view_soon()
        self.event("Headset view settings reset to defaults.")
        return True, ""

    def _save_view_soon(self):
        if self._save_handle:
            self._save_handle.cancel()
        self._save_handle = asyncio.get_running_loop().call_later(1.0, self.view.save)

    # -------------------------------------------------------- quest data
    def on_quest_pose(self, peer, data):
        if peer is not self.quest:
            return
        now = time.monotonic()
        age = None
        if peer.clock_offset_ms is not None and len(data) >= 16:
            t_quest = self.telemetry.peek_t_quest(data)
            if t_quest is not None:
                age = wall_ms() + peer.clock_offset_ms - t_quest
                self.telemetry.pose_age_ms = age
        pkt, recentered = self.gate.on_quest_packet(data, now, age)
        if recentered:
            self.event("Recentered from the Quest.")
        if pkt is not None and self.robot:
            self.robot.send_pose(pkt)

    def on_quest_ctrl(self, peer, data):
        if peer is not self.quest:
            return
        try:
            msg = json.loads(data)
            t = msg.get("t")
        except (ValueError, AttributeError, TypeError):
            return
        if t == "hb":
            peer.hb_t = time.monotonic()
        elif t == "pong":
            self.telemetry.on_pong(peer, msg, msg.get("quest_ts"))
        elif t == "recenter":
            ok, err = self.recenter()
            if not ok:
                self.event(f"Recenter from the Quest refused: {err}")
        elif t == "view":
            # eye spacing / vertical alignment adjusted with the controllers
            ok, err = self.set_view(msg.get("set") or {}, source="quest")
            if not ok:
                self.event(f"View change from the Quest refused: {err}")

    # --------------------------------------------------------------- map
    def on_robot_map(self, peer, data):
        try:
            passed = self.map.apply(data)
        except (ValueError, IndexError) as e:
            self.map_n["bad"] += 1
            log.warning("ignoring a bad map message from the robot: %s", e)
            return
        self.map_n["rx_bytes"] += len(data)
        out = self.map_out
        if out is None:
            return
        for kind, key, rec in passed:
            if kind == map_blocks.CLEAR:
                out.clear()
                out["clear"] = rec
            else:
                out.pop(key, None)          # newest copy, sent after anything older
                out[key] = rec

    def on_robot_map_pose(self, peer, data):
        if self.quest:
            self.quest.send_map_pose(data)

    def on_quest_map_open(self, peer):
        """The Quest's map channel opened: it starts empty, so queue the whole map."""
        if peer is self.quest:
            self.map_out = collections.OrderedDict(
                [("clear", map_blocks.pack_clear())] + list(self.map.blocks.items()))
            self.event(f"Quest map: sending {len(self.map.blocks)} blocks, "
                       f"{self.map.triangles()} triangles.")

    async def _map_sender(self):
        m = self.cfg.constants.get("map", {})
        period = m.get("send_period_ms", 50) / 1000.0
        max_bytes = m.get("max_message_bytes", 60000)
        limit = m.get("quest_buffer_bytes", 1 << 20)
        while True:
            await asyncio.sleep(period)
            q, out = self.quest, self.map_out
            if not (q and out and q.map is not None and q.map.readyState == "open"):
                continue
            # Never queue more than `limit` in the link: a slow Wi-Fi gets the newest blocks, not a backlog.
            while out and q.map.bufferedAmount < limit:
                batch, size = [], 1
                while out:
                    rec = out[next(iter(out))]
                    if batch and size + len(rec) > max_bytes:
                        break
                    out.popitem(last=False)
                    batch.append(rec)
                    size += len(rec)
                for data in map_blocks.messages(batch, max_bytes):
                    q.map.send(data)
                    self.map_n["tx_bytes"] += len(data)

    # ------------------------------------------------------------ status
    def quest_in_xr(self, now=None):
        now = now or time.monotonic()
        q = self.quest
        return bool(q and q.ready and
                    (now - q.hb_t) * 1000.0 <= self.cfg.timeouts["quest_heartbeat"])

    def robot_state_fresh(self, now=None):
        now = now or time.monotonic()
        r = self.robot
        return bool(r and r.state is not None and
                    (now - r.state_t) * 1000.0 <= self.cfg.gate["neck_state_stale_ms"])

    def why_not_arm(self):
        """'' if arming is allowed right now, else the reason in plain words."""
        now = time.monotonic()
        r = self.robot
        if not r or not r.ready:
            return "The robot isn't connected."
        if self.gate.limits is None:
            return "The robot didn't report its neck limits."
        if not self.robot_state_fresh(now):
            return ("The robot isn't reporting the neck's position (video-only run, "
                    "or the servos aren't answering).")
        errs = r.state.get("hw_error") or {}
        if any(errs.values()):
            return f"The robot reports a servo hardware error {errs}."
        if self.gate.source == "quest":
            if not self.quest or not self.quest.ready:
                return "The Quest isn't connected."
            if not self.quest_in_xr(now):
                return "The Quest isn't in VR (press Enter VR in the headset)."
            if not self.gate.head_fresh(now):
                return "No head tracking is arriving from the Quest."
            if not self.gate.recenter_recent(now):
                return "Recenter first: look straight ahead, then press Recenter."
        return ""

    # ---------------------------------------------------------- commands
    def _tell_armed(self):
        msg = {"t": "armed", "v": self.gate.armed}
        for p in (self.robot, self.quest):
            if p:
                p.send_ctrl(msg)

    def arm(self, recenter=False):
        if self.gate.armed:
            return True, ""
        if recenter and self.gate.source == "quest":
            ok, err = self.recenter()
            if not ok:
                return False, err
        why = self.why_not_arm()
        if why:
            return False, why
        st = self.robot.state
        try:
            yaw, pitch = float(st["yaw"]), float(st["pitch"])
        except (KeyError, TypeError, ValueError):
            return False, "The robot's position report is malformed."
        self.gate.arm(time.monotonic(), yaw, pitch)
        self.disarm_reason = ""
        self._tell_armed()
        self.event(f"ARMED (source: {self.gate.source}).")
        return True, ""

    def disarm(self, reason="operator", error=False):
        if not self.gate.armed:
            return
        self.gate.disarm()
        self.disarm_reason = reason
        self._tell_armed()
        self.event(f"Disarmed: {reason}.", error=error)

    def recenter(self):
        if self.gate.source != "quest":
            return False, "Recenter applies to the Quest source; the sliders are already absolute."
        ok, err = self.gate.recenter(time.monotonic())
        if ok:
            self.event("Recentered.")
        return ok, err

    def center(self):
        self.disarm("center requested")
        if not self.robot or not self.robot.send_ctrl({"t": "center"}):
            return False, "The robot isn't connected."
        self.event("Center sent: the neck returns to center slowly.")
        return True, ""

    def set_source(self, source):
        if source not in ("quest", "manual"):
            return False, "source must be 'quest' or 'manual'"
        if source != self.gate.source:
            self.disarm("the pose source changed")
            self.gate.source = source
            self.event(f"Pose source: {source}.")
        return True, ""

    def set_manual(self, yaw, pitch):
        if not self.gate.set_manual(yaw, pitch):
            return False, "yaw and pitch must be finite numbers (radians)"
        return True, ""

    # -------------------------------------------------------------- loops
    async def _watchdog(self):
        while True:
            await asyncio.sleep(0.05)
            sw = self.video_switch
            if sw and time.monotonic() - sw["t"] > VIDEO_SWITCH_TIMEOUT_S:
                self.video_switch = None
                self.event(f"The robot did not come back with {sw['label']} within "
                           f"{VIDEO_SWITCH_TIMEOUT_S} s (see the robot agent's output).",
                           error=True)
            if not self.gate.armed:
                continue
            now = time.monotonic()
            if not self.robot or not self.robot.ready:
                self.disarm("the robot link dropped", error=True)
            elif not self.robot_state_fresh(now):
                self.disarm("the robot stopped reporting the neck's position", error=True)
            elif self.gate.source == "quest" and not self.quest_in_xr(now):
                self.disarm("the Quest heartbeat stopped (headset off, browser "
                            "hidden, or Wi-Fi drop)", error=True)

    async def _manual_loop(self):
        period = 1.0 / self.cfg.gate["manual_rate_hz"]
        while True:
            await asyncio.sleep(period)
            pkt = self.gate.manual_tick(time.monotonic(), wall_ms())
            if pkt is not None and self.robot:
                self.robot.send_pose(pkt)

    # ------------------------------------------------------------- status
    def status(self):
        now = time.monotonic()
        g, r, q, tel = self.gate, self.robot, self.quest, self.telemetry
        ip = self.cfg.pc_ip()
        why = "" if g.armed else self.why_not_arm()
        return {
            "ok": True,
            "server": {
                "uptime_s": round(time.time() - self.started),
                "pc_ip": ip,
                "quest_url": f"https://{ip}:{self.cfg.https_port}" if ip else None,
                "signal_url": f"wss://{ip}:{self.cfg.https_port}{self.cfg.signal_path}" if ip else None,
                "cert_sha256": self.cert_sha256,
                "relay": self.relay.mode,
                "proto": self.cfg.proto,
            },
            "robot": {
                "linked": bool(r),
                "connected": bool(r and r.connected),
                "ready": bool(r and r.ready),
                "commit": r.hello.get("commit") if r else None,
                "simulated": bool(r and str(r.hello.get("commit", "")).startswith("sim")),
                "limits": g.limits and {k: list(v) for k, v in g.limits.items()},
                "video": ({k: v for k, v in (r.hello.get("video") or {}).items() if k != "calib"}
                          if r else None),
                "motors": bool(r.hello.get("motors", True)) if r else None,
                "rtt_ms": r.rtt_ms if r else None,
                "state": r.state if r else None,
                "state_age_ms": round((now - r.state_t) * 1000) if r and r.state else None,
            },
            "quest": {
                "linked": bool(q),
                "connected": bool(q and q.connected),
                "in_xr": self.quest_in_xr(now),
                "tracking": g.head_fresh(now),
                "rtt_ms": q.rtt_ms if q else None,
                "pose_hz": tel.rate["quest_in"],
                "pose_age_ms": None if tel.pose_age_ms is None else round(tel.pose_age_ms, 1),
            },
            "viewers": len(self.viewers),
            "gate": {
                "armed": g.armed,
                "source": g.source,
                "ramping": g.ramping,
                "can_arm": not g.armed and not why,
                "why_not": why,
                "disarm_reason": self.disarm_reason,
                "recenter_age_s": None if g.recenter_t is None else round(now - g.recenter_t, 1),
                "recenter_valid_s": g.recenter_valid_s,
                "target": g.target,
                "out": g.out if g.armed else None,
                "manual": g.manual,
                # where the operator looks, yaw measured from the recenter direction
                "head": g.head_relative() if g.head_fresh(now) else None,
                "pose_out_hz": tel.rate["out"],
                "stale_dropped": g.n["stale"],
                "quest_bad": g.n["quest_bad"],
            },
            "video": {
                "fps": tel.rate["frames"],
                "mbps": tel.mbps,
                "frames": self.relay.frames,
                "keyframes": self.relay.keyframes,
                "age_ms": round((now - self.relay.last_frame_t) * 1000) if self.relay.frames else None,
                "switching": self.video_switch and self.video_switch["label"],
            },
            "view": dict(self.view.values),
            "map": {
                "blocks": len(self.map.blocks),
                "triangles": self.map.triangles(),
                "quest_pending": len(self.map_out) if self.map_out is not None else None,
                "rx_bytes": self.map_n["rx_bytes"],
                "tx_bytes": self.map_n["tx_bytes"],
                "bad": self.map_n["bad"],
            },
            "geometry": {
                "fov": self.geometry["fov"],
                "corrected": bool(self.geometry["rect"]),
                "serial": self.geometry["serial"],
                "size": self.geometry["size"],
            },
            "last_error": self.last_error,
            "events": list(self.events)[-25:],
        }
