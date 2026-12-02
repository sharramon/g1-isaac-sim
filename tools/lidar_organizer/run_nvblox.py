import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from organizer import LidarGridOrganizer, load_settings  # noqa: E402

DEFAULT_CONFIG = Path(__file__).resolve().parents[2] / "config" / "lidar_organizer.json"


def nvblox_command(settings, config_dir):
    # nvblox's own settings come from its YAML; the lidar geometry and topic come from the sensor config.
    organizer = LidarGridOrganizer.from_lidar(settings["lidar"])
    command = ["ros2", "run", "nvblox_ros", "nvblox_node", "--ros-args",
               "--params-file", str(Path(config_dir) / settings["nvblox_params"]),
               "-r", f"pointcloud:={settings['output_topic']}"]
    for name, value in organizer.nvblox_params().items():
        command += ["-p", f"{name}:={str(value).lower()}"]
    return command


def main():
    config = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_CONFIG
    command = nvblox_command(load_settings(config), config.parent)
    print(" ".join(command), flush=True)
    os.execvp(command[0], command)


if __name__ == "__main__":
    main()
