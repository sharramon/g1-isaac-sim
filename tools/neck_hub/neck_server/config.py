"""Configuration: tools/neck_hub/config.yaml plus the shared protocol constants."""

import json
import os
import pathlib
import subprocess

import yaml

PC_DIR = pathlib.Path(__file__).resolve().parent.parent      # tools/neck_hub
# Writable files (certificate, saved view settings) live outside the repo when NECK_STATE_DIR is set.
STATE_DIR = pathlib.Path(os.environ.get("NECK_STATE_DIR", PC_DIR))
CERT_DIR = STATE_DIR / "certs"


class Config:
    def __init__(self, path=None):
        raw = yaml.safe_load((pathlib.Path(path) if path else PC_DIR / "config.yaml").read_text())
        self.raw = raw
        self.interface = raw["interface"]
        self.relay = raw.get("relay", "passthrough")
        self.gate = raw["gate"]
        self.log_level = raw.get("log_level", "INFO")
        self.quest_web = PC_DIR / raw["quest_web"]
        self.constants_path = PC_DIR / raw["constants"]
        self.constants = json.loads(self.constants_path.read_text())
        c = self.constants
        self.proto = c["protocol_version"]
        self.https_port = c["ports"]["https"]
        self.control_port = c["ports"]["control"]
        self.signal_path = c["signal_path"]
        self.timeouts = c["timeouts_ms"]

    def pc_ip(self):
        """This PC's current address on the router link, or None."""
        try:
            out = subprocess.run(["ip", "-j", "-4", "addr", "show", self.interface],
                                 capture_output=True, text=True, timeout=5).stdout
            for iface in json.loads(out):
                for a in iface.get("addr_info", []):
                    if a.get("family") == "inet":
                        return a["local"]
        except Exception:  # noqa: BLE001 — no address is a reportable state, not a crash
            pass
        return None
