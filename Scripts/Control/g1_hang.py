"""Hold the G1's pelvis still, like a gantry, until balance takes over."""

import carb
import numpy as np


_active_hang = None


class G1Hang:
    def __init__(self, controller):
        self.controller = controller
        self.running = False
        self._callback_ids = []
        self._pose = None

    def start(self):
        global _active_hang
        from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager

        if self.running:
            return
        if _active_hang is not None:
            _active_hang.stop()

        # Pin the pelvis where it is now; the joint drives keep their targets.
        positions, orientations = self.controller.robot.get_world_poses()
        self._pose = (positions.copy(), orientations.copy())
        self._still = np.zeros((1, 6), dtype=np.float32)
        try:
            self._callback_ids.append(SimulationManager.register_callback(
                self._on_physics_step, event=IsaacEvents.PRE_PHYSICS_STEP,
                name="g1_hang_step",
            ))
            self._callback_ids.append(SimulationManager.register_callback(
                self._on_timeline_stop, event=IsaacEvents.TIMELINE_STOP,
                name="g1_hang_stop",
            ))
            self.running = True
            _active_hang = self
        except Exception:
            self.stop()
            raise
        carb.log_warn("G1 HANG: pelvis held still")

    def stop(self):
        global _active_hang
        self.running = False
        callback_ids, self._callback_ids = self._callback_ids, []
        if callback_ids:
            from isaacsim.core.simulation_manager import SimulationManager

            for callback_id in callback_ids:
                try:
                    SimulationManager.deregister_callback(callback_id)
                except Exception as error:
                    carb.log_warn(f"G1 hang callback already unavailable: {error}")
        if _active_hang is self:
            _active_hang = None

    def _on_physics_step(self, dt):
        if not self.running:
            return
        # Undo the last step's fall before the next step runs.
        self.controller.robot.set_world_poses(*self._pose)
        self.controller.robot.set_velocities(self._still)

    def _on_timeline_stop(self, event):
        self.stop()


def start(controller):
    hang = G1Hang(controller)
    hang.start()
    return hang


def stop():
    if _active_hang is not None:
        _active_hang.stop()


def is_hanging():
    return _active_hang is not None
