"""Execute in the running Isaac Sim GUI; does not reset/start the robot."""

import sys
from pathlib import Path

scripts = str(Path(__file__).resolve().parents[1])
if scripts not in sys.path:
    sys.path.insert(0, scripts)

from Sensors import g1_ros2

ros_sensors = g1_ros2.start()
