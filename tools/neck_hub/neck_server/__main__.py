"""python -m neck_server — start both listeners.

  https://0.0.0.0:8443   Quest page + wss /signal (Quest, robot)
  http://127.0.0.1:8444  control API + viewer signaling (bring-up UI only)
"""

import argparse
import asyncio
import logging
import signal
import ssl
import sys

from aiohttp import web

from . import app as public_app
from . import control_api
from .certs import ensure_cert
from .config import Config
from .session import Hub

log = logging.getLogger("neck")


async def main():
    ap = argparse.ArgumentParser(prog="neck_server")
    ap.add_argument("--config", help="path to config.yaml (default: tools/neck_hub/config.yaml)")
    args = ap.parse_args()

    cfg = Config(args.config)
    logging.basicConfig(level=getattr(logging, cfg.log_level, logging.INFO),
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
                        datefmt="%H:%M:%S", stream=sys.stdout)
    # the WebRTC libraries are chatty; hear them only when debugging
    if cfg.log_level != "DEBUG":
        for noisy in ("aioice", "aiortc"):
            logging.getLogger(noisy).setLevel(logging.WARNING)
    logging.getLogger("aiohttp.access").setLevel(logging.WARNING)

    ip = cfg.pc_ip()
    cert, key, sha = ensure_cert(ip)
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.load_cert_chain(cert, key)

    hub = Hub(cfg, sha)
    runners = []
    for application, host, port, ctx in (
            (public_app.build(hub), "0.0.0.0", cfg.https_port, tls),
            (control_api.build(hub), "127.0.0.1", cfg.control_port, None)):
        runner = web.AppRunner(application, access_log=None)
        await runner.setup()
        await web.TCPSite(runner, host, port, ssl_context=ctx).start()
        runners.append(runner)
    hub.start_tasks()

    log.info("Quest page:  https://%s:%d", ip or "<no address on %s>" % cfg.interface, cfg.https_port)
    log.info("Robot dials: wss://%s:%d%s", ip, cfg.https_port, cfg.signal_path)
    log.info("Control API: http://127.0.0.1:%d (relay: %s)", cfg.control_port, cfg.relay)
    log.info("Certificate SHA-256 (robot's pc.cert_sha256): %s", sha)

    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)
    await stop.wait()

    log.info("shutting down: disarming and centering the neck")
    await hub.shutdown()
    await asyncio.sleep(0.3)      # let the goodbye messages leave
    for runner in runners:
        await runner.cleanup()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except OSError as e:
        sys.exit(f"neck_server could not start: {e}")
