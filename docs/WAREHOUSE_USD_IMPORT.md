# Warehouse USD Import Issue

## Environment

- Isaac Sim 5.1.0 is running in the `unitree-g1-scene` Docker container.
- The Warehouse asset is the NVIDIA cloud asset `Warehouse01.usd`.
- Its USD path is `https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/ArchVis/Industrial/Buildings/Warehouse/Warehouse01.usd`.

## Observed failure

Dragging `Warehouse01` from the NVIDIA Assets browser into the Stage fails with a `CreatePayload` error. Double-clicking the asset in the browser also fails with `CreatePayloadCommand`. Both traces end with:

```text
Boost.Python.ArgumentError
FileFormat.GetFileExtension(ResolvedPath)
did not match C++ signature:
GetFileExtension(std::__cxx11::basic_string<char, ...>)
```

This is a path-type mismatch in the installed `omni.usd` validation code, not evidence that the Warehouse USD is missing or corrupt. In `is_usd_crate_file_version_supported()`, the resolver result is passed to `is_usd_crate_file()` as an `Ar.ResolvedPath`. That function passes it to `Sdf.FileFormat.GetFileExtension()`, which expects a string. The installed code does not convert a successfully resolved path to a string before that call.

The issue was observed in both drag-and-drop and browser double-click flows. The exact error has also appeared in a [public Isaac Sim 5.1 report](https://github.com/isaac-sim/IsaacLab/issues/4266), though that report's closure did not confirm a fix for this path-validation error.

## Workaround that opened the asset

Opening the Warehouse USD directly through the Script Editor succeeded. In Isaac Sim, open **Window → Script Editor** and run:

```python
import omni.usd

omni.usd.get_context().open_stage(
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/ArchVis/Industrial/Buildings/Warehouse/Warehouse01.usd"
)
```

This opens the Warehouse as the current stage; it does not insert it into an existing scene. Save the current scene before running it. Successful opening shows that Isaac Sim can read the asset from the cloud, while the drag/reference or payload command remains broken.

## Persistent Compose fix

The Compose launch runs `docker/launch_with_usd_path_fix.py` before starting Isaac Sim. The launcher converts a successfully resolved `Ar.ResolvedPath` to its path string before the crate-file checks, while preserving the existing fallback for unresolved paths. It checks the installed `omni.usd` source before patching and leaves it alone if the fix is already present.

Because the patch is applied at startup inside the container, it survives container recreation as long as the container is launched through `compose_start_unitree.yaml`. Recreate the container with `./launch_unitree_sim.sh start` for the updated startup command to take effect. The change does not patch standalone Isaac Sim installations or containers launched another way.

## Previous one-container patch

No NVIDIA-confirmed fix has been identified. A targeted local patch would convert a resolved path to its path string before calling `is_usd_crate_file()` and other string-path checks. For example, in `is_usd_crate_file_version_supported()`:

```python
if isinstance(resolved_path, Ar.ResolvedPath):
    resolved_path = resolved_path.GetPathString()

if not resolved_path:
    carb.log_warn(
        f"Failed to resolve asset path {filepath}, using the original filepath to check crate file info."
    )
    resolved_path = filepath
```

An earlier version of this patch was applied manually to one running `unitree-g1-scene` container. Recreating that container discarded the edit, which is why the same error returned. The Compose startup patch above now reapplies the correction on each launch. A compatible Isaac Sim update containing the correction would remove the need for the local patch.

## Captured screenshots

- `../isaacsim_logs/warehouse_error_drag.png`
- `../isaacsim_logs/warehouse_error_double_click.png`
