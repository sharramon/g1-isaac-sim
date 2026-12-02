"""Start Isaac Sim, optionally open a scene, and run until the window closes."""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "Scripts"))
from ROS2.ros2_environment import restart_with_ros_environment


def parse_args():
    """Our options first, then Isaac Lab's standard ones (--enable_cameras, --headless, ...)."""
    from isaaclab.app import AppLauncher
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", default=None, help="USD file to open at start (container path)")
    AppLauncher.add_app_launcher_args(parser)
    return parser.parse_args()


def load_libraries_before_isaac_sim():
    """Torch must load before Isaac Sim's USD libraries, or the app fails to start."""
    import torch  # noqa: F401
    import pinocchio  # noqa: F401


def start_app(args):
    """Start Isaac Sim; omni.* modules can only be imported after this."""
    from isaaclab.app import AppLauncher
    return AppLauncher(args).app


def open_scene(path):
    """Replace the open stage with the USD file at path."""
    import omni.usd
    if not omni.usd.get_context().open_stage(path):
        raise RuntimeError(f"Could not open scene: {path}")


def main():
    restart_with_ros_environment()  # 1. right ROS settings, or restart with them
    load_libraries_before_isaac_sim()  # 2. torch before Isaac Sim
    args = parse_args()
    app = start_app(args)  # 3. start Isaac Sim
    try:
        if args.scene:
            open_scene(args.scene)  # 4. needs the app running
        while app.is_running():
            app.update()
    finally:
        app.close()


if __name__ == "__main__":
    main()
