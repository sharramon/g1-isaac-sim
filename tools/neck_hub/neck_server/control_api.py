"""Control API on 127.0.0.1 only — what the bring-up UI talks to.

GET  /status
POST /arm {"recenter": bool}   /disarm   /recenter   /center   /stop
POST /source {"source": "quest"|"manual"}
POST /manual {"yaw": rad, "pitch": rad}     slider target (still gated + armed)
POST /video {"mode": name}                   switch the robot's video mode (disarms)
POST /view {setting: value, ...}             headset view settings (view.py)
POST /view/reset                             back to the defaults
ws   /viewer-signal                          receive-only video for the UI

POSTs must be application/json. A web page from another origin cannot send
that without a CORS preflight, which this server never approves, so a stray
browser tab cannot arm the neck.
"""

from aiohttp import web

from .signaling import make_handler


def build(hub):
    app = web.Application()

    async def body(request):
        if request.content_type != "application/json":
            raise web.HTTPUnsupportedMediaType(text="POST application/json")
        try:
            data = await request.json() if request.can_read_body else {}
        except ValueError:
            raise web.HTTPBadRequest(text="invalid JSON") from None
        return data if isinstance(data, dict) else {}

    def reply(ok, err=""):
        return web.json_response({"ok": ok, "error": err, "armed": hub.gate.armed})

    async def status(_request):
        return web.json_response(hub.status())

    async def arm(request):
        data = await body(request)
        return reply(*hub.arm(recenter=bool(data.get("recenter"))))

    async def disarm(request):
        await body(request)
        hub.disarm("operator")
        return reply(True)

    async def recenter(request):
        await body(request)
        return reply(*hub.recenter())

    async def center(request):
        await body(request)
        return reply(*hub.center())

    async def source(request):
        data = await body(request)
        return reply(*hub.set_source(data.get("source")))

    async def manual(request):
        data = await body(request)
        try:
            yaw, pitch = float(data["yaw"]), float(data["pitch"])
        except (KeyError, TypeError, ValueError):
            return reply(False, "yaw and pitch (radians) are required")
        return reply(*hub.set_manual(yaw, pitch))

    async def video(request):
        data = await body(request)
        return reply(*hub.set_video_mode(str(data.get("mode", ""))))

    async def view(request):
        return reply(*hub.set_view(await body(request)))

    async def view_reset(request):
        await body(request)
        return reply(*hub.reset_view())

    app.router.add_get("/status", status)
    app.router.add_post("/video", video)
    app.router.add_post("/view", view)
    app.router.add_post("/view/reset", view_reset)
    app.router.add_post("/arm", arm)
    app.router.add_post("/disarm", disarm)
    app.router.add_post("/recenter", recenter)
    app.router.add_post("/center", center)
    app.router.add_post("/stop", center)      # stop = disarm and return to center
    app.router.add_post("/source", source)
    app.router.add_post("/manual", manual)
    app.router.add_get("/viewer-signal", make_handler(hub, ("viewer",)))
    return app
