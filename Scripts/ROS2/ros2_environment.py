"""Prepare Isaac Sim's bundled ROS libraries before starting its Python process."""

import os
import sys
from pathlib import Path


def internal_ros_library_dir(distro="humble"):
    packages = Path(sys.prefix) / "lib" / f"python{sys.version_info.major}.{sys.version_info.minor}" / "site-packages"
    path = packages / "isaacsim/exts/isaacsim.ros2.bridge" / distro / "lib"
    if not path.is_dir():
        raise RuntimeError(f"Isaac Sim's bundled ROS libraries were not found: {path}")
    return path


def launch_environment(current=None):
    env = dict(os.environ if current is None else current)
    distro = env.get("ROS_DISTRO") or "humble"
    if distro not in ("humble", "jazzy"):
        raise RuntimeError(f"Isaac Sim 5.1 requires ROS Humble or Jazzy, got {distro}")
    library_dir = str(internal_ros_library_dir(distro))
    env["ROS_DISTRO"] = distro
    env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    directories = [path for path in env.get("LD_LIBRARY_PATH", "").split(":") if path]
    if library_dir not in directories:
        directories.insert(0, library_dir)
    env["LD_LIBRARY_PATH"] = ":".join(directories)
    profile = Path(__file__).resolve().parents[2] / "config/fastdds_udp.xml"
    env.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(profile))
    return env


def ros_environment_ready():
    """True if this process already has every setting launch_environment() would set."""
    return all(os.environ.get(key) == value for key, value in launch_environment().items())


def restart_with_ros_environment():
    """Restart this Python process once if its ROS library settings are missing."""
    if not ros_environment_ready():
        os.execve(sys.executable, [sys.executable, *sys.argv], launch_environment())


def require_prepared_process():
    """Stop with a clear message if Isaac Sim was started without the ROS settings."""
    if not ros_environment_ready():
        raise RuntimeError(
            "This Isaac Sim process was started without its ROS library environment. "
            "Save the scene and close this GUI, then reopen with launch_sim.py "
            "--enable_cameras. Do not source system ROS into the simulator's Conda "
            "environment. RViz can remain running."
        )
