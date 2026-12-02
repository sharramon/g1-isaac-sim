#!/usr/bin/env python3
"""Simulated neck robot — stands in for the Jetson's neck_agent.

Speaks the same protocol (protocol/protocol.md): dials wss /signal, sends
hello, offers one H.264 track plus the `pose` and `ctrl` channels, answers
pings, simulates two rate-limited servos and reports neck_state at 20 Hz.
Nothing here touches hardware. Its hello carries commit "sim", which the UI
shows as SIMULATED ROBOT.

The picture is a synthetic side-by-side stereo frame: a bright bar that
slides as the simulated yaw changes and a band that follows the pitch, so
"the camera moved" is visible without a camera.

    .venv/bin/python tools/fake_robot.py                 # local neck_server
    .venv/bin/python tools/fake_robot.py --signal wss://<pc-ip>:8443/signal
"""

import argparse
import asyncio
import fractions
import json
import math
import os
import signal
import struct
import time

import aiohttp
import av
from aiortc import (RTCConfiguration, RTCPeerConnection, RTCRtpSender,
                    RTCSessionDescription)
from aiortc.mediastreams import MediaStreamTrack
from aiortc.sdp import candidate_from_sdp

# Video modes the simulated robot offers (the real one's are in its config.yaml):
# name -> (label, side-by-side width, height, fps). The Neck window switches them.
SIM_MODES = {
    "sim_360_30": ("Sim 360p · 30 fps", 1280, 360, 30),
    "sim_540_30": ("Sim 540p · 30 fps", 1920, 540, 30),
    "sim_188_60": ("Sim 188p · 60 fps", 672, 188, 60),
}
# The real camera's factory calibration (ZED Mini SN15153884, 720p), scaled
# to the simulated size, so the Quest page's lens correction is exercised too.
CALIB_HD = {
    "left": {"fx": 771.115, "fy": 771.045, "cx": 639.395, "cy": 351.4875,
             "k": [-0.0316433, 0.0150756, -0.00467394, 0.00181419]},
    "right": {"fx": 773.525, "fy": 773.695, "cx": 636.455, "cy": 360.313,
              "k": [-0.0324545, 0.0237805, -0.0215984, 0.0142064]},
    "stereo": {"baseline": 63.0051, "ty": 0.0633816, "tz": 0.00219606,
               "rx": -0.00267077, "cv": 0.00539968, "rz": -6.15978e-05},
}


def sim_calib(w, h):
    sx, sy = (w // 2) / 1280.0, h / 720.0
    eye = lambda e: {"fx": e["fx"] * sx, "fy": e["fy"] * sy,  # noqa: E731
                     "cx": (e["cx"] + 0.5) * sx - 0.5, "cy": (e["cy"] + 0.5) * sy - 0.5,
                     "k": list(e["k"])}
    return {"serial": "sim", "left": eye(CALIB_HD["left"]), "right": eye(CALIB_HD["right"]),
            "stereo": dict(CALIB_HD["stereo"])}
LIMITS = {"yaw": [-1.4, 1.4], "pitch": [-0.6, 0.8]}
TRACK_RATE = math.radians(300)
CENTER_RATE = math.radians(30)
POSE_FMT = "<IIdff"


class Neck:
    """Two simulated servos with the robot's safety behaviour."""

    def __init__(self):
        self.yaw = self.pitch = 0.3          # start off-center, like a real neck might
        self.goal = [0.3, 0.3]
        self.armed = False
        self.centering = False
        self.pose_t = 0.0
        self.link_t = time.monotonic()
        self.pose_rx = self.pose_bad = 0
        self.mode = "hold"

    def on_pose(self, data):
        if len(data) != struct.calcsize(POSE_FMT):
            self.pose_bad += 1
            return
        _seq, flags, _t, yaw, pitch = struct.unpack(POSE_FMT, data)
        if not (math.isfinite(yaw) and math.isfinite(pitch)):
            self.pose_bad += 1
            return
        self.pose_rx += 1
        if flags & 1 and self.armed:
            self.goal = [max(LIMITS["yaw"][0], min(LIMITS["yaw"][1], yaw)),
                         max(LIMITS["pitch"][0], min(LIMITS["pitch"][1], pitch))]
            self.pose_t = time.monotonic()
            self.centering = False

    def step(self, dt, linked):
        now = time.monotonic()
        if linked:
            self.link_t = now
        if now - self.link_t > 2.0:
            self.centering = True
        if self.centering:
            self.mode, rate, goal = "center", CENTER_RATE, [0.0, 0.0]
            self.goal = goal
        elif self.armed and now - self.pose_t <= 0.25:
            self.mode, rate, goal = "track", TRACK_RATE, self.goal
        else:
            self.mode, rate, goal = "hold", 0.0, [self.yaw, self.pitch]
            self.goal = goal
        step = rate * dt
        self.yaw += max(-step, min(step, goal[0] - self.yaw))
        self.pitch += max(-step, min(step, goal[1] - self.pitch))

    def state(self):
        return {"t": "neck_state", "ts": time.time() * 1000.0, "mode": self.mode,
                "yaw": round(self.yaw, 4), "pitch": round(self.pitch, 4),
                "goal": {"yaw": round(self.goal[0], 4), "pitch": round(self.goal[1], 4)},
                "temp_c": {"yaw": 36, "pitch": 37}, "hw_error": {"yaw": 0, "pitch": 0},
                "comm_errors": 0, "pose_rx": self.pose_rx, "pose_bad": self.pose_bad}


class StereoPattern(MediaStreamTrack):
    kind = "video"

    def __init__(self, neck, w, h, fps):
        super().__init__()
        self.neck = neck
        self.w, self.h, self.fps = w, h, fps
        self.n = 0
        self.t0 = None
        W, H = w, h
        half = W // 2
        # left eye bluish, right eye reddish, so a swapped eye is obvious
        self.u = bytes([150] * (half // 2) + [110] * (half // 2)) * (H // 2)
        self.v = bytes([110] * (half // 2) + [150] * (half // 2)) * (H // 2)

    async def recv(self):
        if self.t0 is None:
            self.t0 = time.monotonic()
        self.n += 1
        W, H, FPS = self.w, self.h, self.fps
        delay = self.t0 + self.n / FPS - time.monotonic()
        if delay > 0:
            await asyncio.sleep(delay)
        half = W // 2
        # looking left moves the scene right: the bar slides with -yaw
        x = int(half / 2 + self.neck.yaw / 1.4 * (half / 2 - 12))
        x = max(0, min(half - 12, x))
        eye = bytearray(b"\x40" * half)
        for k in range(0, half, 64):           # faint grid for a sense of scale
            eye[k] = 0x70
        eye[x:x + 12] = b"\xeb" * 12
        row = bytes(eye) * 2
        band = bytes(b"\x90" * W)
        y_band = int(H / 2 + self.neck.pitch / 0.8 * (H / 2 - 8))
        y_band = max(0, min(H - 8, y_band))
        ydata = row * y_band + band * 8 + row * (H - y_band - 8)
        frame = av.VideoFrame(W, H, "yuv420p")
        for plane, data in zip(frame.planes, (ydata, self.u, self.v)):
            if plane.line_size == plane.width:
                plane.update(data)
            else:                               # padded rows
                w, ls = plane.width, plane.line_size
                plane.update(b"".join(data[i * w:(i + 1) * w].ljust(ls, b"\0")
                                      for i in range(plane.height)))
        frame.pts = int(self.n * 90000 / FPS)
        frame.time_base = fractions.Fraction(1, 90000)
        return frame


async def session(url, neck, state):
    """One link to the PC. state["mode"] = the video mode to send; a `video`
    command from the PC changes it and ends the session (state["restart"])
    so the main loop reconnects at once with the new size, like the robot."""
    label, W, H, FPS = SIM_MODES[state["mode"]]
    pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    tr = pc.addTransceiver(StereoPattern(neck, W, H, FPS), direction="sendonly")
    tr.setCodecPreferences([c for c in RTCRtpSender.getCapabilities("video").codecs
                            if c.mimeType.lower() == "video/h264"])
    pose = pc.createDataChannel("pose", ordered=False, maxRetransmits=0)
    ctrl = pc.createDataChannel("ctrl", ordered=True)
    done = asyncio.Event()

    @pose.on("message")
    def _pose(data):
        if isinstance(data, bytes):
            neck.on_pose(data)

    @ctrl.on("message")
    def _ctrl(data):
        try:
            m = json.loads(data)
        except ValueError:
            return
        t = m.get("t")
        if t == "ping":
            ctrl.send(json.dumps({"t": "pong", "id": m.get("id"), "ts": m.get("ts"),
                                  "robot_ts": time.time() * 1000.0}))
        elif t == "armed":
            neck.armed = bool(m.get("v"))
            if neck.armed:
                neck.centering = False
        elif t == "center":
            neck.armed, neck.centering = False, True
        elif t == "video":
            mode = m.get("mode")
            if mode not in SIM_MODES:
                ctrl.send(json.dumps({"t": "video_error", "msg": f"unknown video mode {mode!r}"}))
            elif mode != state["mode"]:
                print(f"[sim] switching video to {mode}", flush=True)
                state["mode"], state["restart"] = mode, True
                done.set()

    @pc.on("connectionstatechange")
    def _state():
        print(f"[sim] link: {pc.connectionState}", flush=True)
        if pc.connectionState in ("failed", "closed"):
            done.set()

    async def reporter():
        while not done.is_set():
            await asyncio.sleep(0.05)
            if ctrl.readyState == "open":
                ctrl.send(json.dumps(neck.state()))

    try:
        async with aiohttp.ClientSession() as http, http.ws_connect(url, ssl=False, heartbeat=5) as ws:
            await ws.send_json({"type": "hello", "role": "robot", "proto": 1, "commit": "sim",
                                "limits": LIMITS,
                                "motors": True,
                                "video": {"width": W, "height": H, "fps": FPS, "layout": "sbs",
                                          "mode": state["mode"], "label": label,
                                          "modes": [{"name": n, "label": v[0]}
                                                    for n, v in SIM_MODES.items()],
                                          "calib": sim_calib(W, H)}})
            welcome = await ws.receive_json(timeout=5)
            if welcome.get("type") != "welcome":
                print(f"[sim] refused: {welcome}", flush=True)
                return
            await pc.setLocalDescription(await pc.createOffer())
            await ws.send_json({"type": "offer", "sdp": pc.localDescription.sdp})
            rep = asyncio.ensure_future(reporter())

            async def reader():
                async for msg in ws:
                    if msg.type != aiohttp.WSMsgType.TEXT:
                        continue
                    m = json.loads(msg.data)
                    if m["type"] == "answer":
                        await pc.setRemoteDescription(RTCSessionDescription(m["sdp"], "answer"))
                    elif m["type"] == "ice":
                        c = (m.get("candidate") or {}).get("candidate", "")
                        if c:
                            ice = candidate_from_sdp(c.split(":", 1)[1])
                            ice.sdpMLineIndex = m["candidate"].get("sdpMLineIndex", 0)
                            try:
                                await pc.addIceCandidate(ice)
                            except Exception:  # noqa: BLE001 — duplicates of the SDP's candidates
                                pass
                    elif m["type"] in ("bye", "error"):
                        print(f"[sim] PC said {m}", flush=True)
                        break
                done.set()

            rd = asyncio.ensure_future(reader())
            await done.wait()
            rep.cancel()
            rd.cancel()
    finally:
        await pc.close()


async def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--signal", default="wss://127.0.0.1:8443/signal")
    args = ap.parse_args()
    neck = Neck()
    linked = {"v": False}
    state = {"mode": next(iter(SIM_MODES)), "restart": False}

    async def physics():
        last = time.monotonic()
        while True:
            await asyncio.sleep(0.01)
            now = time.monotonic()
            neck.step(now - last, linked["v"])
            last = now

    asyncio.ensure_future(physics())
    # explicit handlers: a process started in the background can inherit an
    # ignored SIGINT, and the UI stops this with SIGINT
    for sig in (signal.SIGINT, signal.SIGTERM):
        asyncio.get_running_loop().add_signal_handler(sig, lambda: os._exit(0))
    backoff = 1
    while True:
        print(f"[sim] dialing {args.signal}", flush=True)
        try:
            linked["v"] = True
            await session(args.signal, neck, state)
            backoff = 1
        except (aiohttp.ClientError, asyncio.TimeoutError, OSError) as e:
            print(f"[sim] no PC: {e}", flush=True)
        linked["v"] = False
        neck.armed = False
        if state["restart"]:          # a requested video switch: reconnect at once
            state["restart"] = False
            continue
        await asyncio.sleep(backoff)
        backoff = min(backoff * 2, 10)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
