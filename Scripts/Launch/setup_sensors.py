"""Run in Isaac Sim's Script Editor after opening the scene containing G1."""

import sys
from pathlib import Path

scripts = str(Path(__file__).resolve().parents[1])
if scripts not in sys.path:
    sys.path.insert(0, scripts)

from Sensors import g1_sensors

sensors = g1_sensors.start()
