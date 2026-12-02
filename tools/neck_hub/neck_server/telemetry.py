"""Telemetry: round-trip times, clock offsets and per-second rates.

Once a second each data-channel peer gets a `ping`; its `pong` gives the
round trip and (from the peer's own clock in the reply) the clock offset the
pose gate needs to tell how old a Quest sample is.
"""

import asyncio
import struct
import time


class Telemetry:
    def __init__(self, hub):
        self.hub = hub
        self.rate = {"frames": 0.0, "quest_in": 0.0, "out": 0.0}
        self.mbps = 0.0
        self.pose_age_ms = None
        self._ping_id = 0
        self._prev = None

    @staticmethod
    def peek_t_quest(data):
        try:
            return struct.unpack_from("<d", data, 8)[0]
        except struct.error:
            return None

    def on_pong(self, peer, msg, peer_ts):
        now = time.time() * 1000.0
        try:
            sent = float(msg["ts"])
        except (KeyError, TypeError, ValueError):
            return
        rtt = now - sent
        if not 0 <= rtt < 5000:
            return
        peer.rtt_ms = round(rtt, 1)
        if isinstance(peer_ts, (int, float)):
            offset = float(peer_ts) - (sent + rtt / 2.0)
            # smooth, but follow a first reading or a big jump immediately
            old = peer.clock_offset_ms
            peer.clock_offset_ms = offset if old is None or abs(offset - old) > 50 \
                else old + 0.2 * (offset - old)

    async def run(self):
        while True:
            await asyncio.sleep(1.0)
            hub = self.hub
            self._ping_id += 1
            ping = {"t": "ping", "id": self._ping_id, "ts": time.time() * 1000.0}
            for p in (hub.robot, hub.quest):
                if p:
                    p.send_ctrl(ping)

            now = time.monotonic()
            cur = (now, hub.relay.frames, hub.relay.bytes,
                   hub.gate.n["quest_in"], hub.gate.n["out"])
            if self._prev:
                dt = max(now - self._prev[0], 1e-3)
                self.rate = {"frames": round((cur[1] - self._prev[1]) / dt, 1),
                             "quest_in": round((cur[3] - self._prev[3]) / dt, 1),
                             "out": round((cur[4] - self._prev[4]) / dt, 1)}
                self.mbps = round((cur[2] - self._prev[2]) * 8 / dt / 1e6, 2)
            self._prev = cur
            if not hub.gate.head_fresh(now):
                self.pose_age_ms = None
