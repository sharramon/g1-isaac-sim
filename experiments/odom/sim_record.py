"""Headless Isaac Sim run for odometry tests: walk the G1, publish lidar + IMU + true pose.

Runs in the unitree-sim container next to (not inside) the user's GUI sim:
  - ROS 2 on its own domain (default 42), so nothing reaches the GUI sim's RViz;
  - no DDS walking input (the route below sets balance commands directly);
  - Scripts/Joints/g1_dofs.json is not rewritten (save_dof_snapshot is disabled).

    python experiments/odom/sim_record.py --headless --enable_cameras \
        --scene /workspace/Isaac_test/Scenes/full_warehouse.usd --domain 42 --route square

Writes experiments/odom/results/<run>/sim_log.json (true root pose over time, falls, route).
Record the ROS topics from outside with `ros2 bag record` on the same domain.
"""

import argparse
import json
import sys
import time

import numpy as np
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "Scripts"))
from ROS2.ros2_environment import restart_with_ros_environment  # noqa: E402

# (seconds, forward m/s, sideways m/s, yaw rad/s): run after a settle period
ROUTES = {
    "stand": [(20, 0.0, 0.0, 0.0)],
    "line": [(12, 0.4, 0.0, 0.0), (4, 0.0, 0.0, 0.0)],
    "square": [(8, 0.4, 0.0, 0.0), (3.2, 0.0, 0.0, 0.5), (8, 0.4, 0.0, 0.0), (3.2, 0.0, 0.0, 0.5),
               (8, 0.4, 0.0, 0.0), (3.2, 0.0, 0.0, 0.5), (8, 0.4, 0.0, 0.0), (4, 0.0, 0.0, 0.0)],
    "turns": [(6, 0.3, 0.0, 0.3), (6, 0.3, 0.0, -0.3), (6, 0.3, 0.0, 0.3), (4, 0.0, 0.0, 0.0)],
    "arcs": [(12, 0.3, 0.0, 1.2), (12, 0.3, 0.0, -1.2), (4, 0.0, 0.0, 0.0)],   # yaw ~ keyboard strength
    "spin": [(8, 0.0, 0.0, 1.57), (8, 0.0, 0.0, -1.57), (3, 0.0, 0.0, 0.0)],
}
SETTLE_S = 4.0
IMU_TOPIC = "/g1/imu"


def parse_args():
    from isaaclab.app import AppLauncher
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--domain", type=int, default=42)
    ap.add_argument("--route", default="square", choices=sorted(ROUTES))
    ap.add_argument("--hang", type=float, default=4.0, help="seconds to hang still (0 = no hang)")
    ap.add_argument("--run", default=None, help="results folder name (default: route + time)")
    AppLauncher.add_app_launcher_args(ap)
    return ap.parse_args()


def find_prim_named(stage, name):
    for prim in stage.Traverse():
        if prim.GetName() == name:
            return prim
    return None


class SoftImu:
    """Ideal IMU computed from the lidar mount's rigid body, every physics step (200 Hz).

    Isaac's IMU sensor prim would not create headless here, so this does what an ideal IMU
    measures: angular velocity and specific force (acceleration minus gravity), both in the
    body frame. The lidar sits at the mount's origin with no rotation, so the extrinsic is
    identity. Stamped with simulation time, the same clock as the lidar and /tf.
    """

    G = np.array([0.0, 0.0, -9.81])

    def __init__(self, body_path, domain, topic=IMU_TOPIC, frame="g1_lidar"):
        import omni.physx
        import rclpy
        from isaacsim.core.prims import RigidPrim
        from sensor_msgs.msg import Imu
        self._Imu, self.frame = Imu, frame
        self.body = RigidPrim(body_path, name="odom_imu_body", reset_xform_properties=False)
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=domain)
        self.node = rclpy.create_node("odom_soft_imu", context=self.ctx)
        self.pub = self.node.create_publisher(Imu, topic, 200)
        self.v_prev = None
        self.count = 0
        self.sub = omni.physx.get_physx_interface().subscribe_physics_step_events(self._step)

    @staticmethod
    def _rot(q):  # w x y z -> 3x3 (body to world)
        w, x, y, z = q
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    def _step(self, dt):
        from isaacsim.core.simulation_manager import SimulationManager
        if dt <= 0:
            return
        _, q = self.body.get_world_poses()
        vel = np.asarray(self.body.get_velocities())[0]
        R = self._rot(np.asarray(q)[0])
        v, w = vel[:3], vel[3:]
        if self.v_prev is None:
            self.v_prev = v
            return
        f_world = (v - self.v_prev) / dt - self.G
        self.v_prev = v
        f_b, w_b = R.T @ f_world, R.T @ w
        t = float(SimulationManager.get_simulation_time())
        msg = self._Imu()
        msg.header.frame_id = self.frame
        msg.header.stamp.sec = int(t)
        msg.header.stamp.nanosec = int(round((t - int(t)) * 1e9)) % 1000000000
        msg.orientation_covariance[0] = -1.0          # no orientation
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, w_b)
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(float, f_b)
        self.pub.publish(msg)
        self.count += 1

    def close(self):
        self.sub = None
        self.node.destroy_node()
        self.ctx.shutdown()


async def run(args, out_dir, log):
    import asyncio
    import carb
    import omni.kit.app
    import omni.timeline
    import omni.usd

    app = omni.kit.app.get_app()
    timeline = omni.timeline.get_timeline_interface()

    def note(msg):
        carb.log_warn(f"ODOM: {msg}")
        print(f"ODOM: {msg}", flush=True)
        log["events"].append([round(time.time(), 2), msg])

    for _ in range(60):                       # let the scene finish loading
        await app.next_update_async()
    stage = omni.usd.get_context().get_stage()

    # The saved scene still holds ROS-setup leftovers (sensor overs, optical frames, render
    # products, /G1SensorROS2) that make g1_ros2.start() refuse. Drop them in memory only.
    from pxr import Sdf
    layer = stage.GetRootLayer()
    stray = []
    def visit(path):
        if not path.IsPrimPath():
            return
        spec = layer.GetPrimAtPath(path)
        name = path.name
        if path.pathString in ("/G1SensorROS2", "/OdomImuGraph") or (
                path.pathString.startswith("/Render/OmniverseKit/HydraTextures/G1_")) or (
                spec is not None and spec.specifier == Sdf.SpecifierOver and path.pathString.startswith("/World/G1_Robot/")
                and name in ("g1_rgb", "g1_depth", "zed_left", "zed_right", "g1_lidar")):
            stray.append(path)
    layer.Traverse(Sdf.Path.absoluteRootPath, visit)
    for path in sorted(stray, key=lambda p: -p.pathElementCount):
        spec = layer.GetPrimAtPath(path)
        if spec is None:
            continue
        if spec.nameParent:
            del spec.nameParent.nameChildren[spec.name]
        else:
            del layer.rootPrims[spec.name]
    still = [p.pathString for p in stray if layer.GetPrimAtPath(p)]
    note(f"removed {len(stray) - len(still)} saved ROS-setup leftovers in memory "
         f"{[p.pathString for p in stray]}; still there: {still}")

    # Robot startup = Launch/start_robot.py, minus DDS input and the g1_dofs.json snapshot.
    import Utils.record_dof_snapshot as snap
    snap.save_dof_snapshot = lambda *a, **k: None
    noop = out_dir / "no_dds.py"
    noop.write_text("# DDS input disabled for the odometry run\n")
    start_robot = REPO / "Scripts" / "Launch" / "start_robot.py"
    src = start_robot.read_text().replace('"start_dds_input.py"', repr(str(noop)))
    scope = {"__file__": str(start_robot), "__name__": "odom_start_robot"}
    exec(compile(src, str(start_robot), "exec"), scope)
    await scope["robot_startup_task"]
    main = sys.modules["main"]
    balance, controller = main.balance, main.controller
    note("robot started (balancing)")

    from Sensors import g1_ros2
    g1_ros2.start(domain_id=args.domain)
    note(f"sensors on ROS domain {args.domain}")
    lidar = find_prim_named(stage, "g1_lidar")
    from pxr import UsdGeom
    local = UsdGeom.Xformable(lidar).GetLocalTransformation()
    note(f"lidar local pose on its mount: t={list(local.ExtractTranslation())} "
         f"q={local.ExtractRotationQuat()}")
    imu = SoftImu(str(lidar.GetParent().GetPath()), args.domain)
    log["imu_body"], log["lidar_prim"] = str(lidar.GetParent().GetPath()), str(lidar.GetPath())
    note(f"soft IMU on {log['imu_body']}")

    # Optional hang (Launch/hang_robot.py → wait → Launch/release_robot.py); FAST-LIO2 calibrates while hung.
    from isaacsim.core.simulation_manager import SimulationManager
    if args.hang > 0:
        for _ in range(60):                       # balance a moment first, like a real start
            await app.next_update_async()
        def run_script(name):
            path = REPO / "Scripts" / "Launch" / name
            exec(compile(path.read_text(), str(path), "exec"), {"__file__": str(path), "__name__": "odom_" + name})
        run_script("hang_robot.py")
        log["hang_sim_time"] = float(SimulationManager.get_simulation_time())   # same clock as the IMU stamps
        while SimulationManager.get_simulation_time() - log["hang_sim_time"] < args.hang:
            await app.next_update_async()
        run_script("release_robot.py")
        log["release_sim_time"] = float(SimulationManager.get_simulation_time())
        note(f"hung at sim {log['hang_sim_time']:.2f} s, released at {log['release_sim_time']:.2f} s")

    t0 = timeline.get_current_time()
    schedule, start = [], SETTLE_S
    for dur, fwd, side, yaw in ROUTES[args.route]:
        schedule.append((start, start + dur, fwd, side, yaw))
        start += dur
    end = start
    log["route"] = ROUTES[args.route]
    current = None
    while True:
        await app.next_update_async()
        t = timeline.get_current_time() - t0
        cmd = next(((f, s, y) for a, b, f, s, y in schedule if a <= t < b), (0.0, 0.0, 0.0))
        if cmd != current:
            balance.set_command(forward=cmd[0], sideways=cmd[1], yaw_rate=cmd[2])
            current = cmd
            note(f"t={t:.2f} command {cmd}")
        st = controller.read_state()
        p, q = st["root_position"], st["root_orientation_wxyz"]
        log["pose"].append([round(t, 4), *[round(float(v), 4) for v in p], *[round(float(v), 5) for v in q]])
        if float(p[2]) < 0.45:
            note(f"t={t:.2f} FELL (root z {float(p[2]):.2f})")
            log["fell"] = True
            break
        if getattr(balance, "last_error", None):
            note(f"t={t:.2f} balance error: {balance.last_error}")
            break
        if t > end + 1.0:
            note("route done")
            break
    balance.set_command()
    for _ in range(30):
        await app.next_update_async()
    note(f"IMU messages published: {imu.count}")
    log["imu_count"] = imu.count
    imu.close()


def main():
    restart_with_ros_environment()
    # Only the USD fix from docker/launch_with_usd_path_fix.py: that file launches Unitree's
    # sim_main.py when imported, so run just the part above its patch call.
    fix_src = (REPO / "docker" / "launch_with_usd_path_fix.py").read_text().split("\npatch_usd_path_check()\n")[0]
    fix_scope = {}
    exec(compile(fix_src, "launch_with_usd_path_fix.py", "exec"), fix_scope)
    fix_scope["patch_usd_path_check"]()
    import torch  # noqa: F401  (must load before Isaac Sim's USD libraries)
    import pinocchio  # noqa: F401
    args = parse_args()
    from isaaclab.app import AppLauncher
    app = AppLauncher(args).app

    import asyncio
    import omni.usd
    out_dir = REPO / "experiments" / "odom" / "results" / (args.run or f"{args.route}_{time.strftime('%H%M%S')}")
    out_dir.mkdir(parents=True, exist_ok=True)
    log = {"route_name": args.route, "domain": args.domain, "events": [], "pose": [], "fell": False,
           "pose_columns": ["t_sim", "x", "y", "z", "qw", "qx", "qy", "qz"]}
    try:
        if not omni.usd.get_context().open_stage(args.scene):
            raise RuntimeError(f"Could not open scene: {args.scene}")
        task = asyncio.ensure_future(run(args, out_dir, log))
        while app.is_running() and not task.done():
            app.update()
        if task.done() and task.exception():
            log["error"] = repr(task.exception())
            import traceback
            log["traceback"] = "".join(traceback.format_exception(task.exception()))
    finally:
        (out_dir / "sim_log.json").write_text(json.dumps(log))
        print(f"ODOM RESULT {out_dir} fell={log['fell']} error={log.get('error')}", flush=True)
        app.close()


if __name__ == "__main__":
    main()
