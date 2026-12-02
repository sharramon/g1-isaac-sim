"""One WebRTC peer connection per leg (robot, Quest, each desktop viewer).

LAN only: no STUN/TURN. aiortc gathers every local candidate before it
produces an SDP, so our SDPs are complete; we also send each candidate as an
`ice` message for peers that expect trickle.
"""

import json
import logging
import re

from aiortc import (RTCConfiguration, RTCPeerConnection, RTCRtpSender,
                    RTCSessionDescription)
from aiortc.sdp import H264Profile, candidate_from_sdp, parse_h264_profile_level_id

log = logging.getLogger("neck.peers")

_OK_PROFILES = (H264Profile.PROFILE_BASELINE, H264Profile.PROFILE_CONSTRAINED_BASELINE)


def _new_pc():
    return RTCPeerConnection(RTCConfiguration(iceServers=[]))


def parse_ice(cand):
    """An `ice` message's candidate dict -> RTCIceCandidate, or None for the
    end-of-candidates marker."""
    text = (cand or {}).get("candidate") or ""
    if not text.strip():
        return None
    if text.startswith("candidate:"):
        text = text[len("candidate:"):]
    ice = candidate_from_sdp(text)
    ice.sdpMid = cand.get("sdpMid")
    ice.sdpMLineIndex = cand.get("sdpMLineIndex")
    if ice.sdpMid is None and ice.sdpMLineIndex is None:
        ice.sdpMLineIndex = 0
    return ice


def local_ice_messages(sdp):
    """Our SDP's candidates as trickle-style `ice` messages."""
    out, mline = [], -1
    for line in sdp.splitlines():
        if line.startswith("m="):
            mline += 1
        elif line.startswith("a=candidate:") and mline >= 0:
            out.append({"type": "ice",
                        "candidate": {"candidate": line[2:], "sdpMLineIndex": mline}})
    return out


def normalize_h264_offer(sdp):
    """aiortc only accepts H.264 offered as (constrained) baseline with
    packetization-mode 1. The robot's stream is baseline whatever its SDP
    says (level, or a profile string webrtcbin made up), so rewrite the
    offer's fmtp to something aiortc matches. Returns (sdp, changed)."""
    pts = re.findall(r"^a=rtpmap:(\d+) H264/90000", sdp, flags=re.M | re.I)
    changed = False
    for pt in pts:
        m = re.search(rf"^a=fmtp:{pt} (.*)$", sdp, flags=re.M)
        params = {}
        if m:
            for part in m.group(1).strip().split(";"):
                if "=" in part:
                    k, v = part.split("=", 1)
                    params[k.strip()] = v.strip()
        new = dict(params)
        if new.get("packetization-mode") != "1":
            new["packetization-mode"] = "1"
        try:
            ok = parse_h264_profile_level_id(new.get("profile-level-id", "42e01f"))[0] in _OK_PROFILES
        except ValueError:
            ok = False
        if not ok:
            new["profile-level-id"] = "42e01f"
        if new != params:
            changed = True
            line = f"a=fmtp:{pt} " + ";".join(f"{k}={v}" for k, v in new.items())
            if m:
                sdp = sdp[:m.start()] + line + sdp[m.end():]
            else:
                sdp = re.sub(rf"^(a=rtpmap:{pt} H264/90000[^\r\n]*)(\r?\n)",
                             lambda r: r.group(1) + r.group(2) + line + r.group(2),
                             sdp, count=1, flags=re.M | re.I)
    return sdp, changed


def _send_channel(ch, data):
    if ch is not None and ch.readyState == "open":
        ch.send(data)
        return True
    return False


class Peer:
    """Common part: the signaling socket and the peer connection."""

    role = "?"

    def __init__(self, hub, ws, hello):
        self.hub = hub
        self.ws = ws
        self.hello = hello
        self.pc = _new_pc()
        self.pose = None
        self.ctrl = None
        self.map = None                  # map blocks (optional; only a robot that sends a map)
        self.map_pose = None             # the robot's pose for placing the map
        self.rtt_ms = None
        self.clock_offset_ms = None      # peer clock minus PC clock
        self.closed = False

        @self.pc.on("connectionstatechange")
        async def _state():
            log.info("%s leg: %s", self.role, self.pc.connectionState)
            if self.pc.connectionState in ("failed", "closed") and not self.closed:
                await self.hub.drop_peer(self, f"{self.role} WebRTC link {self.pc.connectionState}")

    @property
    def connected(self):
        return self.pc.connectionState == "connected"

    async def signal(self, msg):
        if not self.ws.closed:
            try:
                await self.ws.send_json(msg)
            except (ConnectionError, RuntimeError):
                pass

    async def add_ice(self, cand):
        try:
            ice = parse_ice(cand)
            if ice is not None:
                await self.pc.addIceCandidate(ice)
        except Exception as e:  # noqa: BLE001 — one bad candidate must not end the session
            log.warning("%s: ignoring ICE candidate %r (%s)", self.role, cand, e)

    def send_ctrl(self, obj):
        return _send_channel(self.ctrl, json.dumps(obj))

    def send_pose(self, data):
        return _send_channel(self.pose, data)

    def send_map_pose(self, data):
        return _send_channel(self.map_pose, data)

    async def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            await self.pc.close()
        except Exception:  # noqa: BLE001
            pass
        if not self.ws.closed:
            try:
                await self.ws.close()
            except Exception:  # noqa: BLE001
                pass


class RobotPeer(Peer):
    """The robot offers: one send-only H.264 track plus `pose` and `ctrl`
    data channels it creates itself."""

    role = "robot"

    def __init__(self, hub, ws, hello):
        super().__init__(hub, ws, hello)
        self.state = None            # last neck_state
        self.state_t = 0.0

        @self.pc.on("track")
        def _track(track):
            if track.kind != "video":
                return
            receiver = next((t.receiver for t in self.pc.getTransceivers()
                             if t.receiver.track is track), None)
            self.hub.relay.attach(track, receiver)

        @self.pc.on("datachannel")
        def _channel(ch):
            log.info("robot data channel '%s' open", ch.label)
            if ch.label == self.hub.cfg.constants["channels"]["pose"]:
                self.pose = ch
            elif ch.label == self.hub.cfg.constants["channels"]["ctrl"]:
                self.ctrl = ch

                @ch.on("message")
                def _msg(data):
                    self.hub.on_robot_ctrl(self, data)
            elif ch.label == self.hub.cfg.constants["channels"].get("map"):
                self.map = ch

                @ch.on("message")
                def _map(data):
                    if isinstance(data, bytes):
                        self.hub.on_robot_map(self, data)
            elif ch.label == self.hub.cfg.constants["channels"].get("map_pose"):
                self.map_pose = ch

                @ch.on("message")
                def _map_pose(data):
                    if isinstance(data, bytes):
                        self.hub.on_robot_map_pose(self, data)

    @property
    def ready(self):
        """Able to take pose and control: both channels open."""
        return (not self.closed and self.pose is not None and self.ctrl is not None
                and self.pose.readyState == "open" and self.ctrl.readyState == "open")

    async def on_offer(self, sdp):
        log.debug("robot offer:\n%s", sdp)
        sdp, changed = normalize_h264_offer(sdp)
        # Make this PC the DTLS server. As a DTLS client aiortc only offers
        # ECDSA cipher suites, and the robot's GStreamer 1.16 has an RSA
        # certificate, so that handshake fails. Reading the robot's "actpass"
        # as "active" makes aiortc answer "passive" (server), where its own
        # ECDSA certificate is the one in play.
        sdp = sdp.replace("a=setup:actpass", "a=setup:active")
        if changed:
            log.info("robot offer: H.264 fmtp rewritten so aiortc accepts it")
        await self.pc.setRemoteDescription(RTCSessionDescription(sdp=sdp, type="offer"))
        if not any(t.kind == "video" and t.receiver.track for t in self.pc.getTransceivers()):
            raise ValueError("the robot's offer has no video track")
        await self.pc.setLocalDescription(await self.pc.createAnswer())
        local = self.pc.localDescription.sdp
        if "H264" not in local:
            raise ValueError("no common video codec with the robot (its offer was not H.264 "
                             "this PC can accept)")
        log.debug("answer to the robot:\n%s", local)
        await self.signal({"type": "answer", "sdp": local})
        for msg in local_ice_messages(local):
            await self.signal(msg)


class ClientPeer(Peer):
    """Quest or desktop viewer: the PC offers and sends the video. The Quest
    also gets `pose` and `ctrl` channels."""

    def __init__(self, hub, ws, hello, role):
        super().__init__(hub, ws, hello)
        self.role = role
        self.hb_t = 0.0              # last Quest heartbeat
        self.track = hub.relay.subscribe()
        tr = self.pc.addTransceiver(self.track, direction="sendonly")
        caps = RTCRtpSender.getCapabilities("video").codecs
        h264 = [c for c in caps if c.mimeType.lower() == "video/h264"]
        if hub.relay.mode == "passthrough":
            # the robot's bytes are H.264: nothing else may be negotiated
            tr.setCodecPreferences(h264 + [c for c in caps if c.mimeType.lower() == "video/rtx"])
        if role == "quest":
            ch = hub.cfg.constants["channels"]
            self.pose = self.pc.createDataChannel(ch["pose"], ordered=False, maxRetransmits=0)
            self.ctrl = self.pc.createDataChannel(ch["ctrl"], ordered=True)
            # the map: blocks must all arrive (reliable, in order); the pose only needs the newest
            self.map = self.pc.createDataChannel(ch["map"], ordered=True)
            self.map_pose = self.pc.createDataChannel(ch["map_pose"], ordered=False, maxRetransmits=0)

            @self.map.on("open")
            def _map_open():
                self.hub.on_quest_map_open(self)

            @self.pose.on("message")
            def _pose(data):
                if isinstance(data, bytes):
                    self.hub.on_quest_pose(self, data)

            @self.ctrl.on("message")
            def _ctrl(data):
                self.hub.on_quest_ctrl(self, data)

            @self.ctrl.on("open")
            def _ctrl_open():
                self.hub.on_quest_open(self)

    @property
    def ready(self):
        return (not self.closed and self.pose is not None
                and self.pose.readyState == "open" and self.ctrl.readyState == "open")

    async def start(self):
        await self.pc.setLocalDescription(await self.pc.createOffer())
        local = self.pc.localDescription.sdp
        await self.signal({"type": "offer", "sdp": local})
        for msg in local_ice_messages(local):
            await self.signal(msg)

    async def on_answer(self, sdp):
        await self.pc.setRemoteDescription(RTCSessionDescription(sdp=sdp, type="answer"))

    async def close(self):
        self.hub.relay.unsubscribe(self.track)
        await super().close()
