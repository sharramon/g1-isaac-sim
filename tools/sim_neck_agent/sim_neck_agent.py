#!/usr/bin/env python3
"""sim_neck_agent: Isaac Sim plays the robot's neck_agent for neck_server.

Started from G1_teleoperation_desktop (branch neck) neck/pc/tools/fake_robot.py.
Kept: signaling, hello, the pose/ctrl channels, pings, reconnects.
Swapped: the simulated servos -> ROS 2 topics of the sim neck, and the test
pattern -> the sim ZED images. No Watchdog here: the sim's Watchdog decides.
Added: the map. Mesh blocks from tools/mesh_packer go out on a `map` channel
(a resync is requested whenever it opens), and the robot's pose from /tf on
`map_pose` (see tools/neck_hub/neck_server/map_blocks.py).

    python3 sim_neck_agent.py --signal wss://127.0.0.1:8443/signal
"""

import argparse
import asyncio
import fractions
import json
import math
import os
import signal
import struct
import threading
import time

import sys
from pathlib import Path

import aiohttp
import av
import numpy as np
from aiortc import (RTCConfiguration, RTCPeerConnection, RTCRtpSender,
                    RTCSessionDescription)
from aiortc.mediastreams import MediaStreamTrack
from aiortc.sdp import candidate_from_sdp

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "neck_hub"))
from neck_server import map_blocks  # noqa: E402

TARGET_TOPIC = "/g1/neck/target"
STATE_TOPIC = "/g1/neck/state"
MODE_TOPIC = "/g1/neck/mode"
ZED_TOPICS = ("/g1/zed/left/image_raw", "/g1/zed/right/image_raw")
ZED_INFO_TOPIC = "/g1/zed/left/camera_info"
JOINTS = ("neck_yaw", "neck_pitch")

LIMITS = {"yaw": [-1.4, 1.4], "pitch": [-0.6, 0.8]}   # same as Scripts/Neck/neck.py neck_config
EYE_W, EYE_H, FPS = 672, 376, 30                       # sim ZED per eye; side-by-side is 2x wide
MODE = ("sim_zed", "Sim ZED 376p · 30 fps")
DEFAULT_FOV = [102.0, 69.3]                            # per eye [h, v] degrees, if no camera_info yet
POSE_FMT = "<IIdff"
STATE_FRESH_S = 0.5                                    # older sim state = sim not reporting
MAP_TOPIC = "/g1/map/blocks"                           # tools/mesh_packer output
MAP_RESYNC_TOPIC = "/g1/map/resync"


# --- pure helpers (tested in tests/check_sim_neck_agent.py) ---------------

def decode_pose(data, armed):
    # Pose packet -> (yaw, pitch) to publish, "bad" for a malformed packet, None when not armed.
    if not isinstance(data, bytes) or len(data) != struct.calcsize(POSE_FMT):
        return "bad"
    _seq, flags, _t, yaw, pitch = struct.unpack(POSE_FMT, data)
    if not (math.isfinite(yaw) and math.isfinite(pitch)):
        return "bad"
    if not (flags & 1 and armed):
        return None
    return yaw, pitch


def fov_from_k(k, width, height):
    # Per-eye [h, v] field of view in degrees from a pinhole camera_info K.
    fx, fy = k[0], k[4]
    return [round(math.degrees(2 * math.atan(width / 2 / fx)), 2),
            round(math.degrees(2 * math.atan(height / 2 / fy)), 2)]


def side_by_side(left, right, eye_w=EYE_W, eye_h=EYE_H):
    # Two HxWx3 uint8 images (or None) -> one H x 2W x 3 frame; a missing eye is black.
    blank = np.zeros((eye_h, eye_w, 3), np.uint8)
    eyes = [img if img is not None and img.shape == (eye_h, eye_w, 3) else blank
            for img in (left, right)]
    return np.hstack(eyes)


def neck_state_msg(state, mode, pose_rx, pose_bad, now_ms):
    # Sim state -> the robot's neck_state report. The sim driver's goal equals what it wrote.
    yaw, pitch = state
    return {"t": "neck_state", "ts": now_ms, "mode": mode,
            "yaw": round(yaw, 4), "pitch": round(pitch, 4),
            "goal": {"yaw": round(yaw, 4), "pitch": round(pitch, 4)},
            "temp_c": {"yaw": 0, "pitch": 0}, "hw_error": {"yaw": 0, "pitch": 0},
            "comm_errors": 0, "pose_rx": pose_rx, "pose_bad": pose_bad}


# --- ROS side: one node, spun in a background thread -----------------------

class SimLink:
    """Latest sim values in, neck targets out. Callbacks run on the ROS thread."""

    def __init__(self, map_frame, robot_frame):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image, JointState
        from std_msgs.msg import Empty, String, UInt8MultiArray
        from tf2_ros import Buffer, TransformListener

        rclpy.init()
        self._rclpy, self._JointState = rclpy, JointState
        self.node = rclpy.create_node("sim_neck_agent")
        self._target = self.node.create_publisher(JointState, TARGET_TOPIC, 10)
        self._lock = threading.Lock()
        self.eyes = [None, None]
        self.state = None          # (yaw, pitch)
        self.state_t = 0.0
        self.mode = "hold"
        self.fov = None
        self.pose_rx = self.pose_bad = 0
        self.node.create_subscription(JointState, STATE_TOPIC, self._on_state, 10)
        self.node.create_subscription(String, MODE_TOPIC, self._on_mode, 10)
        self.node.create_subscription(CameraInfo, ZED_INFO_TOPIC, self._on_info, qos_profile_sensor_data)
        for i, topic in enumerate(ZED_TOPICS):
            self.node.create_subscription(Image, topic, lambda m, i=i: self._on_image(i, m),
                                          qos_profile_sensor_data)
        # the map: packed blocks in, a resync request out, and the robot's pose from /tf
        self.map_sink = None       # set by the WebRTC side: called (on the ROS thread) with each message
        self._Empty = Empty
        self._resync = self.node.create_publisher(Empty, MAP_RESYNC_TOPIC, 10)
        self.node.create_subscription(UInt8MultiArray, MAP_TOPIC, self._on_map, 100)
        self.frames = (map_frame, robot_frame)
        self.tf = Buffer()
        self._tf_listener = TransformListener(self.tf, self.node)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def _on_state(self, msg):
        try:
            index = {n: i for i, n in enumerate(msg.name)}
            state = (float(msg.position[index[JOINTS[0]]]), float(msg.position[index[JOINTS[1]]]))
        except (KeyError, IndexError):
            return
        with self._lock:
            self.state, self.state_t = state, time.monotonic()

    def _on_mode(self, msg):
        self.mode = msg.data

    def _on_info(self, msg):
        if self.fov is None and msg.k[0] > 0:
            self.fov = fov_from_k(msg.k, msg.width, msg.height)

    def _on_image(self, i, msg):
        if msg.encoding != "rgb8":
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        self.eyes[i] = img.reshape(msg.height, msg.width, 3)

    def _on_map(self, msg):
        sink = self.map_sink
        if sink is not None:
            sink(bytes(msg.data))

    def request_resync(self):
        self._resync.publish(self._Empty())

    def robot_pose(self):
        # Newest map -> robot transform as a POSE record, or None while /tf doesn't have it.
        try:
            t = self.tf.lookup_transform(*self.frames, self._rclpy.time.Time())
        except Exception:  # noqa: BLE001 — not published yet
            return None
        tr, q = t.transform.translation, t.transform.rotation
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        return map_blocks.pack_pose(stamp, (tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))

    def publish_target(self, yaw, pitch):
        msg = self._JointState()
        msg.name = list(JOINTS)
        msg.position = [float(yaw), float(pitch)]
        self._target.publish(msg)

    def fresh_state(self):
        with self._lock:
            if self.state is None or time.monotonic() - self.state_t > STATE_FRESH_S:
                return None
            return self.state


# --- WebRTC side (kept from fake_robot.py) ---------------------------------

class ZedStereo(MediaStreamTrack):
    kind = "video"

    def __init__(self, sim):
        super().__init__()
        self.sim = sim
        self.n = 0
        self.t0 = None

    async def recv(self):
        if self.t0 is None:
            self.t0 = time.monotonic()
        self.n += 1
        delay = self.t0 + self.n / FPS - time.monotonic()
        if delay > 0:
            await asyncio.sleep(delay)
        frame = av.VideoFrame.from_ndarray(side_by_side(*self.sim.eyes), format="rgb24")
        frame = frame.reformat(format="yuv420p")
        frame.pts = int(self.n * 90000 / FPS)
        frame.time_base = fractions.Fraction(1, 90000)
        return frame


async def session(url, sim, link, pose_hz):
    """One link to the PC. Ends on failure or bye; main() redials."""
    pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    tr = pc.addTransceiver(ZedStereo(sim), direction="sendonly")
    tr.setCodecPreferences([c for c in RTCRtpSender.getCapabilities("video").codecs
                            if c.mimeType.lower() == "video/h264"])
    pose = pc.createDataChannel("pose", ordered=False, maxRetransmits=0)
    ctrl = pc.createDataChannel("ctrl", ordered=True)
    map_ch = pc.createDataChannel("map", ordered=True)
    map_pose = pc.createDataChannel("map_pose", ordered=False, maxRetransmits=0)
    done = asyncio.Event()
    loop = asyncio.get_running_loop()

    def _send_map(data):
        if map_ch.readyState == "open":
            map_ch.send(data)

    @map_ch.on("open")
    def _map_open():
        sim.map_sink = lambda data: loop.call_soon_threadsafe(_send_map, data)
        sim.request_resync()

    @pose.on("message")
    def _pose(data):
        result = decode_pose(data, link["armed"])
        if result == "bad":
            sim.pose_bad += 1
            return
        sim.pose_rx += 1
        if result is not None:
            sim.publish_target(*result)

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
            link["armed"] = bool(m.get("v"))
        elif t == "center":
            link["armed"] = False   # targets stop; the sim's Watchdog holds, then centres
        elif t == "video" and m.get("mode") != MODE[0]:
            ctrl.send(json.dumps({"t": "video_error", "msg": f"unknown video mode {m.get('mode')!r}"}))

    @pc.on("connectionstatechange")
    def _state():
        print(f"[sim] link: {pc.connectionState}", flush=True)
        if pc.connectionState in ("failed", "closed"):
            done.set()

    async def reporter():
        while not done.is_set():
            await asyncio.sleep(0.05)
            state = sim.fresh_state()
            if ctrl.readyState == "open" and state is not None:
                ctrl.send(json.dumps(neck_state_msg(state, sim.mode, sim.pose_rx, sim.pose_bad,
                                                    time.time() * 1000.0)))

    async def pose_sender():
        while not done.is_set():
            await asyncio.sleep(1.0 / pose_hz)
            rec = sim.robot_pose() if map_pose.readyState == "open" else None
            if rec is not None:
                map_pose.send(bytes([map_blocks.VERSION]) + rec)

    try:
        async with aiohttp.ClientSession() as http, http.ws_connect(url, ssl=False, heartbeat=5) as ws:
            await ws.send_json({"type": "hello", "role": "robot", "proto": 1, "commit": "sim",
                                "limits": LIMITS, "motors": True,
                                "video": {"width": 2 * EYE_W, "height": EYE_H, "fps": FPS,
                                          "layout": "sbs", "mode": MODE[0], "label": MODE[1],
                                          "modes": [{"name": MODE[0], "label": MODE[1]}],
                                          "fov": sim.fov or DEFAULT_FOV}})
            welcome = await ws.receive_json(timeout=5)
            if welcome.get("type") != "welcome":
                print(f"[sim] refused: {welcome}", flush=True)
                return
            await pc.setLocalDescription(await pc.createOffer())
            await ws.send_json({"type": "offer", "sdp": pc.localDescription.sdp})
            rep = asyncio.ensure_future(reporter())
            pos = asyncio.ensure_future(pose_sender())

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
            pos.cancel()
            rd.cancel()
    finally:
        sim.map_sink = None
        await pc.close()


async def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--signal", default="wss://127.0.0.1:8443/signal")
    ap.add_argument("--map-frame", default="World", help="frame the map is built in")
    ap.add_argument("--robot-frame", default="g1_lidar", help="frame whose pose places the map")
    ap.add_argument("--pose-hz", type=float, default=30.0, help="robot pose rate for the map")
    args = ap.parse_args()
    sim = SimLink(args.map_frame, args.robot_frame)
    for _ in range(30):                      # camera_info sets the hello's fov; wait up to 3 s
        if sim.fov is not None:
            break
        await asyncio.sleep(0.1)
    print(f"[sim] ZED fov per eye: {sim.fov or DEFAULT_FOV} ({'camera_info' if sim.fov else 'default'})",
          flush=True)
    # explicit handlers: a process started in the background can inherit an ignored SIGINT
    for sig in (signal.SIGINT, signal.SIGTERM):
        asyncio.get_running_loop().add_signal_handler(sig, lambda: os._exit(0))
    backoff = 1
    while True:
        print(f"[sim] dialing {args.signal}", flush=True)
        link = {"armed": False}
        try:
            await session(args.signal, sim, link, args.pose_hz)
            backoff = 1
        except (aiohttp.ClientError, asyncio.TimeoutError, OSError) as e:
            print(f"[sim] no PC: {e}", flush=True)
        await asyncio.sleep(backoff)
        backoff = min(backoff * 2, 10)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
