import carb
import omni.usd
import asyncio
import sys
import omni.kit.app
import omni.timeline

from Joints import get_robot_joints
from Utils.record_dof_snapshot import save_dof_snapshot
from Joints.joint_check import check_joints
from Control.g1_control import G1Controller, configure_policy_physics
from Control.g1_policy import G1Policy
from Control.g1_balance import G1Balance
from isaacsim.core.simulation_manager import SimulationManager


def setup_robot():
    # Get the stage.
    stage = omni.usd.get_context().get_stage()

    if stage is None:
        raise RuntimeError("No stage is open")

    carb.log_info(f"Stage: {stage.GetRootLayer().identifier}")

    # Find the robot.
    robot = stage.GetPrimAtPath("/World/G1_Robot")

    if not robot.IsValid():
        raise RuntimeError("Robot not found at /World/G1_Robot")

    # Find and initialize the articulation.
    articulation_root = get_robot_joints.find_articulation_root(robot)

    if articulation_root is None:
        raise RuntimeError("Robot articulation root not found")

    g1_view = get_robot_joints.create_articulation(articulation_root)
    g1_view.initialize()

    # Save the current joint information.
    save_dof_snapshot(
        g1_view,
        "/workspace/Isaac_test/Scripts/Joints/g1_dofs.json",
    )

    # Validate and map the joints.
    joint_mapping = check_joints(g1_view.dof_names)

    for name, index in joint_mapping["scene_indices"].items():
        carb.log_info(f"DOF {index}: {name}")

    return g1_view, joint_mapping


async def main(arm_pose="recorded", previous_startup=None):
    global controller, policy, balance

    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()

    try:
        # A cancelled startup can still execute its cleanup and stop physics.
        # Wait for that cleanup BEFORE starting a new timeline. gather treats
        # the old task's cancellation as a result, while cancellation of this
        # new task still propagates normally to the outer cleanup below.
        if previous_startup is not None:
            await asyncio.gather(previous_startup, return_exceptions=True)

        # Let the previous Stop/reset finish.
        await app.next_update_async()

        # Configure physics while stopped: inference assumes 200 Hz dynamics.
        configure_policy_physics()
        timeline.play()

        # Wait for Isaac Sim to create the physics view.
        for _ in range(120):
            await app.next_update_async()

            if SimulationManager.get_physics_sim_view() is not None:
                break
        else:
            raise RuntimeError("Physics failed to initialize")

        g1_view, joint_mapping = setup_robot()

        controller = G1Controller(g1_view)
        policy = G1Policy(controller.joint_names, joint_mapping)
        policy.load_policy(
            "/home/code/unitree_sim_isaaclab/assets/model/policy.onnx"
        )

        carb.log_info("Robot and policy initialized")

        balance = G1Balance(controller, policy)
        # Choose the arm posture as part of initialization. A reference test
        # therefore does not need to stop/start an already-running balance loop.
        balance.set_command()
        balance.start(arm_pose=arm_pose)

    except (Exception, asyncio.CancelledError):
        _stop_balance()
        timeline.stop()
        raise


def _stop_balance():
    # The first source reload may still retain an instance of the older class,
    # which did not have stop(). Subsequent runs detach the new callbacks here.
    current_balance = globals().get("balance")
    stop = getattr(current_balance, "stop", None)
    if stop is not None:
        stop()


def stop_main():
    # Close input sources before detaching balance and invalidating physics.
    for module_name in ("DDS.g1_command_receiver", "Control.g1_input", "Control.g1_hang"):
        module = sys.modules.get(module_name)
        stop = getattr(module, "stop", None)
        if stop is not None:
            try:
                stop()
            except Exception as error:
                carb.log_warn(f"Could not detach {module_name}: {error}")
    # Remove physics callbacks before Stop invalidates articulation handles.
    _stop_balance()
    task = globals().get("startup_task")

    if task is not None and not task.done():
        task.cancel()

    omni.timeline.get_timeline_interface().stop()


def start_main(arm_pose="recorded"):
    global startup_task

    if arm_pose not in ("recorded", "reference"):
        raise ValueError("arm_pose must be 'recorded' or 'reference'")
    previous_startup = globals().get("startup_task")
    stop_main()
    startup_task = asyncio.ensure_future(main(
        arm_pose=arm_pose, previous_startup=previous_startup
    ))


if __name__ == "__main__":
    start_main()

