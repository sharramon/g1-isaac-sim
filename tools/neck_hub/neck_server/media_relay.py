"""Video relay: the robot's one track, fanned out to the Quest and viewers.

passthrough (default) forwards the robot's H.264 frames untouched. aiortc
can *send* pre-encoded packets but has no public way to *receive* them, so
attach() swaps the receiver's private decoder queue for a tap that hands
each reassembled frame to us instead of the decoder. That is why
requirements.txt pins the aiortc version.

transcode decodes with aiortc and lets each sender re-encode. It needs no
private hook but aiortc's encoder is capped at 3 Mbps / 30 fps.

Consumers outlive robot sessions: when the robot reconnects, timestamps are
shifted so they keep rising and the Quest keeps the same track.
"""

import asyncio
import fractions
import logging
import queue
import time

import av
from aiortc.mediastreams import MediaStreamError, MediaStreamTrack

log = logging.getLogger("neck.relay")

TIME_BASE = fractions.Fraction(1, 90000)
_TAP_ATTR = "_RTCRtpReceiver__decoder_queue"
_SSRC_ATTR = "_RTCRtpReceiver__active_ssrc"


def is_keyframe(data):
    """True if an Annex-B H.264 access unit starts a decodable sequence
    (contains an SPS or an IDR slice before any other slice)."""
    i, n = 0, len(data)
    while True:
        i = data.find(b"\x00\x00\x01", i)
        if i < 0 or i + 3 >= n:
            return False
        nal = data[i + 3] & 0x1F
        if nal in (5, 7):
            return True
        if nal == 1:
            return False
        i += 3


class FanoutTrack(MediaStreamTrack):
    """One consumer's video track. Yields whatever the relay queues: encoded
    av.Packet (passthrough) or decoded av.VideoFrame (transcode)."""

    kind = "video"

    def __init__(self):
        super().__init__()
        self.q = asyncio.Queue(maxsize=30)
        self.need_key = True

    async def recv(self):
        if self.readyState != "live":
            raise MediaStreamError
        item = await self.q.get()
        if item is None:
            raise MediaStreamError
        return item

    def stop(self):
        super().stop()
        try:
            self.q.put_nowait(None)
        except asyncio.QueueFull:
            pass


class _TapQueue(queue.Queue):
    """Stands in for RTCRtpReceiver's decoder queue: frames go to the relay
    instead of the decoder; the stop sentinel still reaches the thread."""

    def __init__(self, sink):
        super().__init__()
        self._sink = sink

    def put(self, item, *args, **kwargs):
        if item is None:
            return super().put(None, *args, **kwargs)
        _codec, frame = item
        self._sink(frame.data, frame.timestamp)


class Relay:
    def __init__(self, mode):
        self.mode = mode
        self.consumers = set()
        self.frames = 0
        self.bytes = 0
        self.keyframes = 0
        self.last_frame_t = 0.0
        self._ts_shift = 0
        self._last_ts = 0
        self._new_source = True
        self._reader = None
        self._receiver = None

    # ---------------------------------------------------------- consumers
    def subscribe(self):
        t = FanoutTrack()
        self.consumers.add(t)
        self.request_keyframe()
        return t

    def request_keyframe(self):
        """Ask the robot for a keyframe now (RTCP PLI) so a new or lagging
        consumer need not wait for the next periodic one. Best effort: the
        robot also sends one every second on its own."""
        rx = self._receiver
        if rx is None:
            return
        for ssrc in list(getattr(rx, _SSRC_ATTR, {})):
            asyncio.ensure_future(self._pli(rx, ssrc))

    @staticmethod
    async def _pli(rx, ssrc):
        try:
            await rx._send_rtcp_pli(ssrc)
        except Exception:  # noqa: BLE001 — best effort
            pass

    def unsubscribe(self, track):
        self.consumers.discard(track)
        track.stop()

    # ------------------------------------------------------------- source
    def attach(self, track, receiver):
        """Called for the robot's video track, before its receiver starts."""
        self._new_source = True
        self._receiver = receiver
        if self.mode == "passthrough":
            if not hasattr(receiver, _TAP_ATTR):
                log.error("aiortc no longer has %s: falling back to transcode", _TAP_ATTR)
                self.mode = "transcode"
            else:
                setattr(receiver, _TAP_ATTR, _TapQueue(self._on_encoded))
                return
        self._reader = asyncio.ensure_future(self._read_decoded(track))

    def detach(self):
        self._receiver = None
        if self._reader:
            self._reader.cancel()
            self._reader = None

    def _shifted(self, ts):
        if self._new_source:
            # keep timestamps rising across robot sessions (1 s gap)
            self._ts_shift = self._last_ts + 90000 - ts
            self._new_source = False
        ts += self._ts_shift
        self._last_ts = max(self._last_ts, ts)
        return ts

    def _count(self, size):
        self.frames += 1
        self.bytes += size
        self.last_frame_t = time.monotonic()

    def _on_encoded(self, data, timestamp):
        self._count(len(data))
        key = is_keyframe(data)
        if key:
            self.keyframes += 1
        pkt = av.Packet(data)
        pkt.pts = self._shifted(timestamp)
        pkt.time_base = TIME_BASE
        for t in self.consumers:
            if t.need_key:
                if not key:
                    continue
                t.need_key = False
            if t.q.full():
                # consumer fell behind: drop its backlog, resume at the next keyframe
                while not t.q.empty():
                    t.q.get_nowait()
                t.need_key = True
                self.request_keyframe()
                continue
            t.q.put_nowait(pkt)

    async def _read_decoded(self, track):
        try:
            while True:
                frame = await track.recv()
                self._count(0)
                frame.pts = self._shifted(frame.pts or 0)
                frame.time_base = TIME_BASE
                for t in self.consumers:
                    if not t.q.full():
                        t.q.put_nowait(frame)
        except (MediaStreamError, asyncio.CancelledError):
            pass
