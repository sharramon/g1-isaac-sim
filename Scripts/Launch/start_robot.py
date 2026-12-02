"""Start the scene G1 in centimetres or metres and attach DDS movement input.

Run this file in Isaac Sim's Script Editor with the scene open. It reloads main,
initializes physics, applies the tested inertia correction in centimetre scenes,
starts recorded-arm balancing, and then starts the DDS receiver.
Launch Scripts/send_commands_keyboard.py in a separate terminal afterward.

Metre scenes retain their original inertias. The centimetre branch assumes the
unconverted explicitly authored inertias from the tested Unitree asset. It does
not save changes to the USD.
"""

import asyncio
import importlib
import sys
import traceback
from pathlib import Path

import carb
import numpy as np
import omni.usd

from pxr import Usd, UsdGeom, UsdPhysics


async def start_robot():
    main = None

    try:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            raise RuntimeError("No scene is open.")

        units = float(UsdGeom.GetStageMetersPerUnit(stage))
        mass_unit = float(UsdPhysics.GetStageKilogramsPerUnit(stage))
        carb.log_warn(f"G1 STARTUP: metersPerUnit={units}")

        centimetres = bool(np.isclose(units, 0.01))
        metres = bool(np.isclose(units, 1.0))
        if not (centimetres or metres):
            raise RuntimeError(
                "This startup supports centimetres (metersPerUnit=0.01) "
                "or metres (metersPerUnit=1.0)."
            )

        root = stage.GetPrimAtPath("/World/G1_Robot")
        if not root.IsValid():
            raise RuntimeError("Robot not found at /World/G1_Robot.")

        scripts = Path("/workspace/Isaac_test/Scripts")
        if not scripts.is_dir():
            scripts = Path(__file__).resolve().parents[1]

        # Detach any old receiver before the balance controller is replaced.
        old_receiver = sys.modules.get("DDS.g1_command_receiver")
        if old_receiver is not None:
            old_receiver.stop()

        carb.log_warn("G1 STARTUP: initializing robot")
        path = scripts / "Launch" / "reload_main.py"
        exec(
            compile(path.read_text(encoding="utf-8"), str(path), "exec"),
            {"__file__": str(path), "arm_pose": "recorded"},
        )

        main = importlib.import_module("main")
        await main.startup_task

        robot = main.controller.robot
        balance = main.balance
        if not robot.is_physics_handle_valid():
            raise RuntimeError("Physics handle is invalid.")
        balance.stop()

        names = list(robot.body_names)
        original = np.asarray(robot.get_body_inertias()).copy()
        expected = original.copy()
        factor = 1.0 / (mass_unit * units**2) if centimetres else 1.0
        bodies = {
            prim.GetName(): prim
            for prim in Usd.PrimRange(root)
            if prim.HasAPI(UsdPhysics.RigidBodyAPI)
        }

        changed = []
        for index, name in enumerate(names):
            prim = bodies.get(name)
            if prim is None:
                continue
            attr = prim.GetAttribute("physics:diagonalInertia")
            diagonal = attr.Get() if attr else None
            if diagonal is None or not np.any(np.asarray(diagonal) > 0.0):
                continue
            # Preserve automatic collider-derived inertias; only convert the
            # explicitly authored inertias from the source metre-based asset.
            expected[0, index] *= factor
            changed.append(name)

        if centimetres and not changed:
            raise RuntimeError("No explicit inertias found.")

        if centimetres:
            robot.set_body_inertias(expected)
            carb.log_warn(f"INERTIA TEST: updated {len(changed)} bodies")
        else:
            carb.log_warn("G1 STARTUP: metre scene; keeping original body inertias")
        actual = np.asarray(robot.get_body_inertias()).copy()
        requested_matrices = expected[0].reshape(-1, 3, 3)
        actual_matrices = actual[0].reshape(-1, 3, 3)
        difference = np.linalg.norm(
            actual_matrices - requested_matrices, axis=(1, 2)
        )
        magnitude = np.linalg.norm(requested_matrices, axis=(1, 2))
        relative_error = difference / np.maximum(magnitude, 1e-12)
        worst = int(np.argmax(relative_error))

        carb.log_warn(
            f"INERTIA VERIFY: worst body={names[worst]}; "
            f"relative matrix error={relative_error[worst]:.8g}"
        )
        for index in dict.fromkeys([names.index("pelvis"), worst]):
            requested_si = (
                np.linalg.eigvalsh(requested_matrices[index]) * mass_unit * units**2
            )
            actual_si = (
                np.linalg.eigvalsh(actual_matrices[index]) * mass_unit * units**2
            )
            carb.log_warn(f"INERTIA VERIFY: body={names[index]}")
            carb.log_warn(f"  requested={requested_si.tolist()} kg*m^2")
            carb.log_warn(f"  actual={actual_si.tolist()} kg*m^2")

        if not np.all(np.isfinite(relative_error)):
            raise RuntimeError("Non-finite inertia readback.")
        if relative_error[worst] > 1e-4:
            raise RuntimeError(
                "Inertia update mismatch. See INERTIA VERIFY values above."
            )

        balance.set_command()
        balance.start(arm_pose="recorded")
        carb.log_warn("INERTIA TEST: verification passed; recorded-arm balance started")

        # Attach DDS only after initialization and inertia verification finish.
        path = scripts / "Launch" / "start_dds_input.py"
        exec(
            compile(path.read_text(encoding="utf-8"), str(path), "exec"),
            {"__file__": str(path), "__name__": "__main__"},
        )
        carb.log_warn(
            "G1 STARTUP: ready; balance and DDS input running. "
            "Launch send_commands_keyboard.py in a separate terminal."
        )

    except asyncio.CancelledError:
        receiver = sys.modules.get("DDS.g1_command_receiver")
        if receiver is not None:
            receiver.stop()
        if main is not None:
            main.stop_main()
        raise
    except Exception:
        receiver = sys.modules.get("DDS.g1_command_receiver")
        if receiver is not None:
            receiver.stop()
        if main is not None:
            main.stop_main()
        carb.log_error("G1 STARTUP FAILED:\n" + traceback.format_exc())


robot_startup_task = asyncio.ensure_future(start_robot())
