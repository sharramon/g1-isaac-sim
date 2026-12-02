import carb
import omni.usd

import Scripts.Joints.get_robot_joints as get_robot_joints

from pxr import Usd, UsdPhysics, UsdGeom

# Get the stage
stage = omni.usd.get_context().get_stage()
carb.log_info(
    f"Stage: {stage.GetRootLayer().identifier if stage else 'None'}"
)
# Get Robot
robot = stage.GetPrimAtPath("/World/G1_Robot") if stage else None
found = robot is not None and robot.IsValid()
carb.log_info(f"Robot prim found: {found}")

# Set articulation
if found:
    articulation_root = get_robot_joints.find_articulation_root(robot)

    if articulation_root is not None:
        g1_view = get_robot_joints.create_articulation(articulation_root)

