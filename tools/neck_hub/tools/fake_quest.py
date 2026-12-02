#!/usr/bin/env python3
"""Connect to neck_server as the Quest would, and check the map that arrives.

Receives the `map` and `map_pose` channels, keeps the blocks the same way the
page does, and prints what arrived; --save writes every map message received
(length-prefixed) so the page's own decoder can be run on them
(tests/check_quest_map.js --stream). Video is accepted and ignored.

    python3 fake_quest.py --seconds 20 [--save map_stream.bin]
"""

import argparse
import asyncio
import json
import struct
import sys
import time
from pathlib import Path

import aiohttp
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
from aiortc.sdp import candidate_from_sdp

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from neck_server import map_blocks  # noqa: E402


async def run(url, seconds, save):
    pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    cache = map_blocks.MapCache()
    stats = {"map_msgs": 0, "map_bytes": 0, "poses": 0, "pose": None}
    saved = bytearray()
    t0 = time.monotonic()

    @pc.on("track")
    def _track(track):
        async def drain():
            while True:
                try:
                    await track.recv()
                except Exception:  # noqa: BLE001 — track ended
                    return
        asyncio.ensure_future(drain())

    @pc.on("datachannel")
    def _channel(ch):
        if ch.label == "map":
            @ch.on("message")
            def _map(data):
                stats["map_msgs"] += 1
                stats["map_bytes"] += len(data)
                saved.extend(struct.pack("<I", len(data)) + data)
                cache.apply(data)
        elif ch.label == "map_pose":
            @ch.on("message")
            def _pose(data):
                stats["poses"] += 1
                for kind, _, rec in map_blocks.records(data):
                    if kind == map_blocks.POSE:
                        stats["pose"] = map_blocks.unpack_pose(rec)
        elif ch.label == "ctrl":
            @ch.on("message")
            def _ctrl(data):
                m = json.loads(data)
                if m.get("t") == "ping":
                    ch.send(json.dumps({"t": "pong", "id": m.get("id"), "ts": m.get("ts"),
                                        "quest_ts": time.time() * 1000.0}))

    async with aiohttp.ClientSession() as http, http.ws_connect(url, ssl=False) as ws:
        await ws.send_json({"type": "hello", "role": "quest", "proto": 1})

        async def reader():
            async for msg in ws:
                if msg.type != aiohttp.WSMsgType.TEXT:
                    continue
                m = json.loads(msg.data)
                if m["type"] == "offer":
                    await pc.setRemoteDescription(RTCSessionDescription(m["sdp"], "offer"))
                    await pc.setLocalDescription(await pc.createAnswer())
                    await ws.send_json({"type": "answer", "sdp": pc.localDescription.sdp})
                elif m["type"] == "ice":
                    c = (m.get("candidate") or {}).get("candidate", "")
                    if c:
                        ice = candidate_from_sdp(c.split(":", 1)[1])
                        ice.sdpMLineIndex = m["candidate"].get("sdpMLineIndex", 0)
                        try:
                            await pc.addIceCandidate(ice)
                        except Exception:  # noqa: BLE001
                            pass
                elif m["type"] in ("bye", "error"):
                    print(f"PC said {m}", flush=True)
                    return

        rd = asyncio.ensure_future(reader())
        await asyncio.sleep(seconds)
        rd.cancel()
    await pc.close()
    dt = time.monotonic() - t0
    pose = stats["pose"]
    print(f"map: {len(cache.blocks)} blocks, {cache.triangles()} triangles; "
          f"{stats['map_msgs']} messages, {stats['map_bytes'] / 1024:.0f} KiB in {dt:.0f} s")
    print(f"robot pose: {stats['poses']} packets ({stats['poses'] / dt:.1f} Hz)"
          + (f", last at ({pose[1][0]:.2f}, {pose[1][1]:.2f}, {pose[1][2]:.2f}) t={pose[0]:.2f}" if pose else ""))
    if save:
        Path(save).write_bytes(bytes(saved))
        print(f"saved {len(saved) / 1024:.0f} KiB of map messages to {save}")
    return len(cache.blocks), cache.triangles()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--signal", default="wss://127.0.0.1:8443/signal")
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--save")
    args = ap.parse_args()
    asyncio.run(run(args.signal, args.seconds, args.save))


if __name__ == "__main__":
    main()
