"""Apply the Isaac Sim USD path compatibility fix, then launch the scene."""

from pathlib import Path
import glob
import os


UTILS_GLOB = (
    "/opt/conda/envs/unitree_sim_env/lib/python3.11/site-packages/"
    "isaacsim/extscache/omni.usd-*/omni/usd/_impl/utils.py"
)

OLD_CHECK = '''    if isinstance(resolved_path, Ar.ResolvedPath) and not resolved_path.GetPathString():
        # If the asset path is not resolved, use the original filepath to check crate file info.
        carb.log_warn(f"Failed to resolve asset path {filepath}, using the original filepath to check crate file info.")
        resolved_path = filepath
'''

FIXED_CHECK = '''    if isinstance(resolved_path, Ar.ResolvedPath):
        resolved_path = resolved_path.GetPathString()

    if not resolved_path:
        # If the asset path is not resolved, use the original filepath to check crate file info.
        carb.log_warn(f"Failed to resolve asset path {filepath}, using the original filepath to check crate file info.")
        resolved_path = filepath
'''


def patch_usd_path_check() -> None:
    matches = glob.glob(UTILS_GLOB)
    if len(matches) != 1:
        raise RuntimeError(f"Expected one omni.usd utils.py, found {len(matches)}: {matches}")

    utils_path = Path(matches[0])
    source = utils_path.read_text()
    if FIXED_CHECK in source:
        print(f"USD path validation fix already present in {utils_path}", flush=True)
        return
    if source.count(OLD_CHECK) != 1:
        raise RuntimeError(f"Expected the known unpatched path check exactly once in {utils_path}")

    utils_path.write_text(source.replace(OLD_CHECK, FIXED_CHECK, 1))
    print(f"Applied USD path validation fix in {utils_path}", flush=True)


patch_usd_path_check()

os.execvp(
    "conda",
    [
        "conda",
        "run",
        "-n",
        "unitree_sim_env",
        "python",
        "/home/code/unitree_sim_isaaclab/sim_main.py",
        "--device",
        "cpu",
        "--enable_cameras",
        "--task",
        "Isaac-Move-Cylinder-G129-Dex1-Wholebody",
        "--robot_type",
        "g129",
        "--enable_dex1_dds",
        "--kit_args=--/log/file=/workspace/Isaac_test/isaacsim_logs/isaacsim.log --/exts/isaacsim.asset.browser/data/hide_file_without_thumbnails=false",
    ],
)
