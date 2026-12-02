"""HTTPS listener: the Quest page, the shared constants, and wss /signal."""

from aiohttp import web

from .config import STATE_DIR
from .signaling import make_handler


def build(hub):
    cfg = hub.cfg
    app = web.Application()

    @web.middleware
    async def no_cache(request, handler):
        resp = await handler(request)
        resp.headers["Cache-Control"] = "no-cache"
        return resp

    app.middlewares.append(no_cache)

    async def index(_request):
        return web.FileResponse(cfg.quest_web / "index.html")

    async def constants(_request):
        return web.FileResponse(cfg.constants_path)

    async def map_snapshot(_request):
        # A saved map for testing the page without a robot (tools/mesh_packer/dump_mesh.py).
        path = STATE_DIR / "map_snapshot.bin"
        if not path.is_file():
            raise web.HTTPNotFound(text="no map snapshot: run tools/mesh_packer/dump_mesh.py")
        return web.FileResponse(path)

    app.router.add_get("/", index)
    app.router.add_get("/constants.json", constants)
    app.router.add_get("/map_snapshot.bin", map_snapshot)
    app.router.add_get(cfg.signal_path, make_handler(hub, ("robot", "quest")))
    app.router.add_static("/", cfg.quest_web)
    return app
