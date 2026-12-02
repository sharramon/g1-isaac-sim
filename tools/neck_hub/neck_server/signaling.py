"""Signaling over WebSocket: hello / welcome, then offer, answer, ice, bye.

The same handler serves both listeners; `roles` says who may connect there
(robot and quest on the HTTPS port, viewer on the localhost control port).
"""

import asyncio
import json
import logging

from aiohttp import WSMsgType, web

log = logging.getLogger("neck.signal")

HELLO_TIMEOUT_S = 5


def make_handler(hub, roles):
    async def handler(request):
        ws = web.WebSocketResponse(heartbeat=15)
        await ws.prepare(request)
        who = request.remote

        async def refuse(msg):
            hub.event(f"Refused a connection from {who}: {msg}", error=True)
            await ws.send_json({"type": "error", "msg": msg})
            await ws.close()
            return ws

        try:
            hello = json.loads((await ws.receive(timeout=HELLO_TIMEOUT_S)).data)
        except (asyncio.TimeoutError, TypeError, ValueError):
            return await refuse("expected a hello message first")
        if not isinstance(hello, dict) or hello.get("type") != "hello":
            return await refuse("expected a hello message first")
        role = hello.get("role")
        if role not in roles:
            return await refuse(f"role '{role}' is not accepted on this port")
        if hello.get("proto") != hub.cfg.proto:
            return await refuse(f"PC speaks protocol {hub.cfg.proto}, {role} speaks "
                                f"{hello.get('proto')}")
        await ws.send_json({"type": "welcome", "proto": hub.cfg.proto})

        peer = await hub.add_peer(role, ws, hello)
        why = "signaling closed"
        try:
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                try:
                    m = json.loads(msg.data)
                    kind = m.get("type")
                except (ValueError, AttributeError):
                    continue
                if kind == "offer" and role == "robot":
                    await peer.on_offer(m["sdp"])
                elif kind == "answer" and role != "robot":
                    await peer.on_answer(m["sdp"])
                elif kind == "ice":
                    await peer.add_ice(m.get("candidate"))
                elif kind == "bye":
                    why = "peer said bye"
                    break
        except Exception as e:  # noqa: BLE001 — a broken session must not take the server down
            why = f"signaling error: {e}"
            hub.event(f"{role} session failed: {e}", error=True)
            await peer.signal({"type": "error", "msg": str(e)})
        finally:
            if not peer.closed:
                await hub.drop_peer(peer, why)
        return ws

    return handler
