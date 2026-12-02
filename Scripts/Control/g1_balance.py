"""Run the policy through a physics callback; the GUI still owns simulation."""

import carb
import numpy as np


_active_balance = None


class G1Balance:
    """Own the movement request and control-loop timing, not the model maths."""

    def __init__(self, controller, policy):
        # Keep the two existing objects: controller talks to the simulated robot;
        # policy calculates corrections from that robot's measurements.
        self.controller = controller
        self.policy = policy
        if controller.joint_names != policy.joint_names:
            raise ValueError("Controller and policy must use the same joint order")
        self.running = False
        self.last_error = None
        self._callback_ids = []
        self._stage_subscription = None
        self._step_count = 0
        self._targets = None
        self.arm_targets = None
        self.arm_pose_mode = None

        # Start with zero requested walking/turning speed and 0.8 m body height.
        # Inference starts only when main.py calls start().
        self.set_command()

    def set_command(
        self, forward=0.0, sideways=0.0, yaw_rate=0.0, height=0.8
    ):
        """Store forward/sideways m/s, turning rad/s, and body height metres.

        Zero speed asks the active policy loop to stand still. The height is a
        model input, not a replacement for the root height in the reset file.
        The next inference reads this request; no separate publisher is needed.
        """
        command = np.array(
            [forward, sideways, yaw_rate, height], dtype=np.float32
        )
        if not np.isfinite(command).all():
            raise ValueError("Movement command must contain finite values")
        self.command = command

    def reset_and_hold(self):
        """Restore the recorded pose and send fixed joint-angle targets.

        The robot's joints resist movement, but its floating body can still tip.
        This method stops active inference and returns to recorded-pose holding.
        """
        self.stop()
        self.controller.reset_and_hold()
        self.policy.reset_history()

    def start(self, arm_pose="recorded"):
        """Start once using recorded arms, or reference arms for a baseline test."""
        global _active_balance
        import omni.timeline
        import omni.usd
        from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager

        if arm_pose not in ("recorded", "reference"):
            raise ValueError("arm_pose must be 'recorded' or 'reference'")
        if self.running:
            if arm_pose != self.arm_pose_mode:
                raise RuntimeError("Stop the balance loop before changing its starting pose")
            return
        timeline = omni.timeline.get_timeline_interface()
        if not timeline.is_playing():
            raise RuntimeError(
                "Timeline is not playing; use main.start_main() to initialize physics"
            )
        if not self.controller.robot.is_physics_handle_valid():
            raise RuntimeError("Initialize a fresh articulation after timeline Stop")
        if self.policy.policy is None:
            raise RuntimeError("Load the ONNX policy before starting balance")
        if not np.isclose(
            SimulationManager.get_physics_dt(),
            self.policy.settings["physics_dt"], rtol=0, atol=1e-6,
        ):
            raise ValueError("Balance requires 0.005-second physics steps")

        # Even constructing a second balance object must not create two loops.
        if _active_balance is not None:
            _active_balance.stop()

        self.controller.configure_drives()
        # Select the arm posture BEFORE registering callbacks. The reference
        # baseline uses this same startup path, with no second start/reset.
        
        # Initialize the physical robot at the policy reference pose.
        self.controller.reset_to_stand(
            self.policy.reference_positions[None, :]
        )

        self.arm_pose_mode = arm_pose

        # Request the desired arms from the first policy control cycle.
        if arm_pose == "recorded":
            self.arm_targets = self.controller.reset_positions[
                0, self.policy.arm_indices
            ].copy()
        else:
            self.arm_targets = self.policy.reference_positions[
                self.policy.arm_indices
            ].copy()
        
        self.policy.reset_history()
        self._targets = self.controller.hold_positions.copy()
        self._step_count = 0
        self.last_error = None

        try:
            # A pre-step callback writes targets BEFORE the next physics step.
            # Never call app.update(), env.step(), or sim.step() from here.
            self._callback_ids.append(SimulationManager.register_callback(
                self._on_physics_step, event=IsaacEvents.PRE_PHYSICS_STEP,
                name="g1_balance_step",
            ))
            self._callback_ids.append(SimulationManager.register_callback(
                self._on_timeline_stop, event=IsaacEvents.TIMELINE_STOP,
                name="g1_balance_stop",
            ))
            self._stage_subscription = (
                omni.usd.get_context().get_stage_event_stream()
                .create_subscription_to_pop(self._on_stage_event)
            )
            self.running = True
            _active_balance = self
        except Exception:
            self.stop()
            raise

        carb.log_info(
            f"G1 balance started: 200 Hz physics, 50 Hz policy; arms={arm_pose}"
        )

    def update(self, dt):
        """Run one control tick; this method does not advance simulation."""
        if not np.isclose(
            dt, self.policy.settings["physics_dt"], rtol=0, atol=1e-6
        ):
            raise ValueError("Balance requires 0.005-second physics steps")

        # The drives work every physics step. The model chooses new targets on
        # steps 0,4,8,...: every 0.02 simulated seconds, or 50 times per second.
        if self._step_count % self.policy.settings["policy_decimation"] == 0:
            state = self.controller.read_state()
            self._targets = self.policy.compute_targets(
                state, self.command, arm_targets=self.arm_targets
            )
        self.controller.set_joint_targets(self._targets)
        self._step_count += 1

    def _on_physics_step(self, dt):
        if not self.running:
            return
        try:
            self.update(dt)
        except Exception as error:
            import omni.timeline

            # Keep the first useful error instead of repeating it every frame.
            # Pause also prevents the robot falling while its loop is detached.
            self.last_error = str(error)
            self.stop()
            omni.timeline.get_timeline_interface().pause()
            carb.log_error(f"G1 balance stopped and physics paused: {error}")

    def stop(self):
        """Detach callbacks; existing joint drives retain their last targets."""
        global _active_balance
        self.running = False
        callback_ids, self._callback_ids = self._callback_ids, []
        if callback_ids:
            from isaacsim.core.simulation_manager import SimulationManager

            for callback_id in callback_ids:
                try:
                    SimulationManager.deregister_callback(callback_id)
                except Exception as error:
                    # Opening a new stage can clear SimulationManager first.
                    carb.log_warn(f"G1 callback already unavailable: {error}")
        self._stage_subscription = None
        if _active_balance is self:
            _active_balance = None

    def _on_timeline_stop(self, event):
        self.stop()

    def _on_stage_event(self, event):
        import omni.usd

        if event.type in (
            int(omni.usd.StageEventType.CLOSING),
            int(omni.usd.StageEventType.OPENED),
        ):
            self.stop()
