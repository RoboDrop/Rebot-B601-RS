import json
import plistlib
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from rebot_planner.hardware import Hardware, _LiveControl, reported_torque_offset, geometry_pose, ripple_feedforward, torque_ripple_spec, next_control_tick, MOVING_FRICTION_NM, MOVING_FRICTION_NEGATIVE_NM, moving_friction
from rebot_planner.collision_monitor import CollisionMonitorError
from rebot_planner.model import HOME, ROOT, LOWER
from rebot_planner.planning import plan_sequence
from rebot_planner.motion import MAX_VELOCITY


class FakeMotor:
    def __init__(self, index, owner):
        self.index = index
        self.owner = owner
        self.pos = HOME[index] / ((0.05 / 4.71) if index == 6 else 1)
        self.watchdog = 0
        self.mode = 0
        self.enabled = False
        self.reporting = False
        # Optional torque model (owner.report_torque): reported torque is
        # kp*(cmd - pos) + ff, and owner.external_nm[index] deflects the joint
        # by external/kp against the position servo (so it appears in the torque).
        self.command = None
        self.reports = 0

    def robstride_set_active_report(self, enabled):
        self.reporting = enabled

    def robstride_get_param_f32(self, *args, **kwargs):
        return self.pos

    def robstride_get_param_i8(self, *args, **kwargs):
        return self.mode

    def robstride_get_param_u32(self, *args, **kwargs):
        return self.watchdog if not self.owner.bad_watchdog else 0

    def robstride_write_param_u32(self, address, value):
        self.watchdog = value
        self.owner.calls.append(("watchdog", self.index, address, value))

    def get_state(self):
        return SimpleNamespace(
            pos=self.pos,
            vel=0,
            t_mos=self.owner.temperature,
            t_rotor=25,
            fault_code=self.owner.fault,
            status_code=2 if self.enabled else 0,
        )

    def get_state_snapshot(self):
        if not self.reporting:
            return None
        snapshot = SimpleNamespace(
            feedback_age_s=self.owner.age,
            state=SimpleNamespace(
                pos=self.pos,
                vel=0,
                t_mos=self.owner.temperature,
                t_rotor=25,
                fault_code=0,
            ),
        )
        if getattr(self.owner, "report_torque", False):
            missing = getattr(self.owner, "missing_torque", ())
            if self.index in missing:
                snapshot.state.torq = None
            elif self.command is None or not self.enabled:
                snapshot.state.torq = 0.0
            else:
                pos, vel, kp, kd, tau = self.command
                snapshot.state.torq = kp * (pos - self.pos) + tau
        if getattr(self.owner, "sequenced", False):
            self.reports += 1
            snapshot.feedback_sequence = self.reports
        return snapshot

    def ensure_mode(self, *args):
        self.owner.calls.append(("mode", self.index))
        self.mode = 0

    def send_mit(self, pos, vel, kp, kd, tau):
        self.pos = pos
        if getattr(self.owner, "report_torque", False):
            self.command = (pos, vel, kp, kd, tau)
            external = (getattr(self.owner, "external_nm", None) or {}).get(self.index, 0.)
            if external and kp > 0:
                self.pos = pos - external / kp
        self.owner.calls.append(("command", self.index, pos, vel, kp, kd, tau))

    def enable(self):
        self.enabled = True
        self.owner.calls.append(("enable", self.index))

    def disable(self):
        self.enabled = False
        self.owner.calls.append(("disable", self.index))

    def close(self):
        pass


class FakeController:
    def __init__(self, channel):
        self.calls = []
        self.age = 0.0
        self.temperature = 25
        self.fault = 0
        self.bad_watchdog = False
        self.motors = []

    def add_robstride_motor(self, motor_id, host, model):
        m = FakeMotor(motor_id - 1, self)
        self.motors.append(m)
        return m

    def poll_feedback_once(self):
        pass

    def close(self):
        pass


class ClearMonitor:
    def __init__(self, *args, **kwargs):
        self.warning = ""

    def initial(self, q, check_abort):
        check_abort()

    def check(self, q):
        pass

    def close(self):
        pass


class ClearModel:
    def collision(self, q):
        return None

    def tcp(self, q):
        return [0, 0, 0]


class HardwareTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.config = json.loads((ROOT / "config/hardware.example.json").read_text())
        self.path = Path(self.temp.name) / "hardware.json"
        self.controllers = []

    def make(self, verified=True, allowed=True):
        self.config.update(calibration_verified=verified, profile_verified=verified)
        self.path.write_text(json.dumps(self.config))
        hw = Hardware(self.path, allowed, FakeController)
        self.controllers.append(hw)
        return hw

    def tearDown(self):
        for hw in self.controllers:
            hw.shutdown()
        self.temp.cleanup()

    def plan(self):
        return {
            "start": HOME,
            "duration": 0.05,
            "obstacles": [],
            "frames": [{"t": 0, "q": HOME}, {"t": 0.05, "q": HOME}],
        }

    def test_startup_and_connect_do_not_enable_or_move(self):
        hw = self.make()
        self.assertIsNone(hw.controller)
        hw.connect()
        self.assertEqual(hw.controller.calls, [])
        self.assertEqual(hw.phase, "ready")
        self.assertTrue(all(m.reporting for m in hw.motors))

    def test_command_rate_is_session_only_and_requires_fresh_disabled_motors(self):
        from rebot_planner.server import Application
        hw = self.make()
        app = Application(hw)
        before = self.path.read_bytes()
        self.assertEqual(hw.status()["control_hz"], 50)
        with self.assertRaises(ValueError): hw.set_control_rate(100)
        hw.connect()
        calls = list(hw.controller.calls)
        for bad in (True, None, "100", 49, 75, 101, 150, 201, 300, 401, 800, float("nan")):
            with self.assertRaises(ValueError): hw.set_control_rate(bad)
        with self.assertRaisesRegex(ValueError, "only control_hz"):
            app.post("/api/control-rate", {"control_hz": 100, "kp": [1]*7})
        self.assertEqual(app.post("/api/control-rate", {"control_hz": 100})["control_hz"], 100)
        self.assertEqual(hw.status()["configured_control_hz"], 50)
        self.assertEqual(hw.controller.calls, calls)
        self.assertEqual(self.path.read_bytes(), before)
        for phase in ("preparing", "running", "holding", "stopping", "recording", "fault"):
            hw.phase = phase
            with self.assertRaises(ValueError): hw.set_control_rate(50)
        hw.phase = "ready"
        hw.motors[6].enabled = True
        with self.assertRaisesRegex(ValueError, "disabled"): hw.set_control_rate(50)
        hw.motors[6].enabled = False
        hw.controller.age = 1
        with self.assertRaises(Exception): hw.set_control_rate(50)
        self.assertEqual(hw.control_hz, 100)

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_soft_wrist_softens_only_j4_j6_inside_free_space_runs(self):
        self.config['free_space_wrist'] = {'kp': [20, 20, 20], 'kd': [2, 2, 2], 'source': 'test'}
        hw = self.make()
        hw.connect()
        plan = {**self.plan(), 'duration': 1.2, 'interpolation': 'septic',
                'pieces': [{'start': 0., 'end': 1.2, 'q0': list(HOME), 'q1': list(HOME)}],
                'soft_wrist': {'intervals': [[0., 1.2]], 'ramp_s': .3}}
        hw.execute(plan)
        deadline = time.monotonic() + 8
        while hw.phase not in ("holding", "fault") and time.monotonic() < deadline:
            hw.heartbeat(hw.lease)
            time.sleep(.01)
        self.assertEqual(hw.phase, "holding", hw.error)
        rows = [r for r in hw.motion_trace()["samples"] if r["phase"] == "motion"]
        kp, kd = hw.config['kp'], hw.config['kd']
        middle = [r for r in rows if .4 < r["trajectory_time"] < .8]
        ends = [r for r in rows if r["trajectory_time"] < .02 or r["trajectory_time"] > 1.18]
        self.assertTrue(middle and ends)
        for r in middle:
            self.assertEqual([c[2] for c in r["motor_commands"][:3]], kp[:3])
            self.assertEqual([c[3] for c in r["motor_commands"][:3]], kd[:3])
            np.testing.assert_allclose([c[2] for c in r["motor_commands"][3:6]], [20] * 3)
            np.testing.assert_allclose([c[3] for c in r["motor_commands"][3:6]], [2] * 3)
        for r in ends:  # blended back to (nearly) the commissioned gains at both ends
            self.assertGreater(min(c[2] for c in r["motor_commands"][3:6]), 20 + .9 * (kp[3] - 20))
        self.assertEqual([c[2] for c in hw.hold_commands], kp[:hw.motor_count])
        self.assertEqual(hw.motion_trace()["hardware"]["free_space_wrist"]["kp"], [20, 20, 20])
        hw.stop()
        hw.worker.join(1)

    STIFF = {'kp': [100, 300, 300, 100, 100, 100], 'kd': [6, 20, 20, 5, 5, 5], 'source': 'test'}

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_stiff_steps_raise_every_joint_gain_only_inside_their_intervals(self):
        self.config['stiff_gains'] = dict(self.STIFF)
        hw = self.make()
        hw.connect()
        plan = {**self.plan(), 'duration': 1.2, 'interpolation': 'septic',
                'pieces': [{'start': 0., 'end': 1.2, 'q0': list(HOME), 'q1': list(HOME)}],
                'stiff': {'intervals': [[.4, .7]], 'ramp_s': .3}}
        hw.execute(plan)
        deadline = time.monotonic() + 8
        while hw.phase not in ("holding", "fault") and time.monotonic() < deadline:
            hw.heartbeat(hw.lease)
            time.sleep(.01)
        self.assertEqual(hw.phase, "holding", hw.error)
        rows = [r for r in hw.motion_trace()["samples"] if r["phase"] == "motion"]
        kp, kd = hw.config['kp'], hw.config['kd']
        middle = [r for r in rows if .42 < r["trajectory_time"] < .68]
        outside = [r for r in rows if r["trajectory_time"] < .08]
        self.assertTrue(middle and outside)
        for r in middle:
            np.testing.assert_allclose([c[2] for c in r["motor_commands"][:6]], self.STIFF['kp'])
            np.testing.assert_allclose([c[3] for c in r["motor_commands"][:6]], self.STIFF['kd'])
            self.assertEqual(r["stiff_weight"], 1.)
        for r in outside:
            self.assertEqual([c[2] for c in r["motor_commands"][:6]], kp[:6])
            self.assertEqual(r["stiff_weight"], 0.)
        self.assertEqual([c[2] for c in hw.hold_commands], kp[:hw.motor_count])  # holds stay commissioned
        self.assertEqual([c[3] for c in hw.hold_commands], kd[:hw.motor_count])
        self.assertEqual(hw.motion_trace()["hardware"]["stiff_gains"]["kp"], self.STIFF['kp'])
        hw.stop()
        hw.worker.join(1)

    def test_stiff_gains_can_only_stiffen_within_bounds_and_are_required_by_stiff_plans(self):
        for bad in ({**self.STIFF, 'kp': [40, 300, 300, 100, 100, 100]},    # softer than commissioned J1
                    {**self.STIFF, 'kp': [101, 300, 300, 100, 100, 100]},   # more than double J1
                    {**self.STIFF, 'kd': [6, 20, 20, 5, 5.5, 5]},           # RS00 kd cap
                    {**self.STIFF, 'kp': [100, 300, 300]},
                    {'kp': self.STIFF['kp'], 'kd': self.STIFF['kd']}):
            self.config['stiff_gains'] = bad
            with self.assertRaises(ValueError):
                self.make()
        self.config.pop('stiff_gains')
        hw = self.make()
        hw.connect()
        with self.assertRaisesRegex(ValueError, "no stiff_gains"):
            hw.execute({**self.plan(), 'stiff': {'intervals': [[0., .05]], 'ramp_s': .3}})
        self.assertEqual(hw.phase, "ready")

    def test_profile_gains_must_fit_each_drive_mit_range(self):
        # motorbridge silently clamps RS00 (J4-J7) kd to 5; a profile above it would not run as written.
        kd = list(self.config['kd'])
        for joint, value in ((4, 7.1), (7, 5.01)):
            self.config['kd'] = kd[:joint - 1] + [value] + kd[joint:]
            with self.assertRaisesRegex(ValueError, f"J{joint} .*RS-00 MIT range"):
                self.make()
        self.config['kd'] = [10, 10, 10] + kd[3:]  # RS06 (J1-J3) allows kd up to 100
        self.make()

    def test_reported_torque_offset_is_validated_and_removed_from_live_guard_torque(self):
        self.assertEqual(reported_torque_offset({}).tolist(), [0.] * 6)
        for bad in ({'nm': [0, 0, .6, 0, 0, 0], 'source': 'x'}, {'nm': [0, 0, .2], 'source': 'x'},
                    {'nm': [0, 0, .2, 0, 0, 0]}, {'nm': [0, 0, float('nan'), 0, 0, 0], 'source': 'x'}):
            self.config['reported_torque_offset'] = bad
            with self.assertRaises(ValueError):
                self.make()
        self.config['reported_torque_offset'] = {'nm': [0, 0, .226, 0, 0, 0], 'source': 'test'}
        hw = self.make()
        sha = hw._live_hardware_identity()
        live = _LiveControl([1, 1, 1, 1, 1, 1, 1], None, reported_torque_offset(hw.config))
        np.testing.assert_allclose(live.torque([1., 2., 5.226, 0., 0., 0.]), [1., 2., 5., 0., 0., 0.])
        self.assertIsNone(live.torque([1., None, 5., 0., 0., 0.]))
        del self.config['reported_torque_offset']
        self.assertNotEqual(self.make()._live_hardware_identity(), sha)  # recorded passes keyed to the offset

    def test_soft_wrist_gains_can_only_soften_and_are_required_by_soft_plans(self):
        for bad in ({'kp': [20, 20, 200], 'kd': [2, 2, 2], 'source': 'x'},
                    {'kp': [20, 20, 20], 'kd': [2, 2, 9], 'source': 'x'},
                    {'kp': [0, 20, 20], 'kd': [2, 2, 2], 'source': 'x'},
                    {'kp': [20, 20], 'kd': [2, 2, 2], 'source': 'x'},
                    {'kp': [20, 20, 20], 'kd': [2, 2, 2]}):
            self.config['free_space_wrist'] = bad
            with self.assertRaises(ValueError):
                self.make()
        del self.config['free_space_wrist']
        hw = self.make()
        hw.connect()
        with self.assertRaisesRegex(ValueError, "no free_space_wrist gains"):
            hw.execute({**self.plan(), 'soft_wrist': {'intervals': [[0., .05]], 'ramp_s': .3}})
        self.assertEqual(hw.phase, "ready")

    def test_force_guard_keeps_its_50_hz_cadence_at_any_command_rate(self):
        from rebot_planner.hardware import _LiveControl, GUARD_PERIOD_S
        for hz, jitter in ((50, .001), (100, 0.), (200, 0.), (400, 0.)):
            live = _LiveControl([1] * 7)
            calls = []
            live.guard.update = lambda now, *a, **k: calls.append(now)
            live.guard.readout = lambda: dict(live.idle)
            rng = np.random.default_rng(hz)
            now, end = 10., 12.
            context = {'move_id': 'm', 'kind': 'goto', 'direction': 1, 'progress': 0., 'force_n': 20.}
            while now < end:
                live.update(now, context, True, np.zeros(6), np.zeros(6), None, np.zeros(7), np.zeros(7))
                now += 1 / hz + rng.uniform(-jitter, jitter)
            spacing = np.diff(calls)
            # 50 Hz: every tick, as measured; faster loops: every 20 ms, never faster.
            self.assertGreaterEqual(spacing.min(), GUARD_PERIOD_S - .0025 - 1e-9, hz)
            self.assertAlmostEqual(len(calls) / (end - 10.), 50., delta=2., msg=hz)
            self.assertEqual(calls[0], 10.)  # a new move is evaluated on its first tick

    def test_live_sessions_are_refused_above_the_force_guard_rate(self):
        hw = self.make()
        hw.connect()
        hw.set_control_rate(400)
        self.assertEqual(hw.control_hz, 400)
        with self.assertRaisesRegex(ValueError, "Live sessions run at up to 200 Hz"):
            hw.execute({**self.plan(), "live": True, "jog": True})
        self.assertEqual(hw.phase, "ready")
        self.assertIsNone(hw.worker)

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_both_rates_skip_delayed_sends_and_stop_every_motor(self):
        for hz in (50, 100, 200, 400):
            hw = self.make()
            hw.connect()
            hw.set_control_rate(hz)
            clock = SimpleNamespace(now=100.)
            clock.monotonic = lambda: clock.now
            original = hw.motors[3].send_mit
            delayed = []
            def send(*args):
                if hw.phase == "running" and not delayed:
                    delayed.append(True)
                    clock.now += 2.5/hz
                original(*args)
            def wait(abort, deadline, **kwargs):
                clock.now = max(clock.now, deadline)
                if clock.now >= 101.2:
                    abort.set()
            hw.motors[3].send_mit = send
            # A deterministic clock isolates the injected send delay from host
            # scheduling jitter while exercising the real worker and trace.
            with patch("rebot_planner.hardware.time", clock), \
                 patch("rebot_planner.hardware.wait_control_deadline", wait):
                hw.execute(self.plan())
                hw.worker.join(2)
            self.assertFalse(hw.worker.is_alive())
            self.assertFalse(hw.error)
            trace = hw.motion_trace()
            self.assertEqual(trace["control_hz"], hz)
            self.assertTrue(any(r["skipped_ticks"] == 2 for r in trace["samples"]))
            intervals = [r["command_interval"] for r in trace["samples"] if r["command_interval"]]
            self.assertGreater(min(intervals), .99/hz)
            self.assertEqual(set(c[1] for c in hw.controller.calls if c[0] == "disable"), set(range(7)))
            self.assertTrue(all(not m.enabled for m in hw.motors))

    def test_diagnostics_read_only_and_unavailable_fields(self):
        hw = self.make()
        hw.connect()
        before = list(hw.controller.calls)
        report = hw.diagnostics()
        self.assertTrue(report["read_only"])
        self.assertIsNone(report["firmware_version"])
        self.assertEqual(len(report["motors"]), 7)
        self.assertIn("unavailable", report["motors"][0]["parameters"]["cogging_compensation_enabled"])
        self.assertEqual(hw.controller.calls, before)
        hw.motors[0].enabled = True
        with self.assertRaisesRegex(ValueError, "disabled"):
            hw.diagnostics()
        hw.motors[0].enabled = False
        hw.phase = "running"
        with self.assertRaisesRegex(ValueError, "idle"):
            hw.diagnostics()

    def test_connect_restores_reporting_after_motor_power_cycle(self):
        hw = self.make()
        hw.connect()
        for motor in hw.motors:
            motor.reporting = False
        hw.refresh()
        self.assertEqual(hw.phase, "fault")
        hw.connect()
        self.assertEqual(hw.phase, "ready")
        self.assertTrue(all(m.reporting for m in hw.motors))
        self.assertEqual(hw.controller.calls, [])

    def test_out_of_range_pose_connects_but_cannot_execute(self):
        class RestingController(FakeController):
            def add_robstride_motor(self, motor_id, host, model):
                motor = super().add_robstride_motor(motor_id, host, model)
                if motor_id == 2:
                    motor.pos = LOWER[1] - 0.01
                return motor

        hw = self.make()
        hw.factory = RestingController
        state = hw.connect()
        self.assertEqual(state["phase"], "ready")
        self.assertEqual(state["actual"][1], LOWER[1] - 0.01)
        self.assertIn("J2", state["pose_warning"])
        self.assertEqual(hw.refresh()["phase"], "ready")
        with self.assertRaisesRegex(ValueError, "J2"):
            hw.execute(self.plan())
        self.assertEqual(hw.controller.calls, [])
        hw.motors[1].pos = HOME[1]
        self.assertEqual(hw.refresh()["pose_warning"], "")

    def test_connection_still_rejects_missing_reports(self):
        hw = self.make()
        with patch.object(FakeMotor, "robstride_set_active_report", return_value=None):
            with self.assertRaisesRegex(RuntimeError, "Missing RobStride active-report"):
                hw.connect()
        self.assertEqual(hw.phase, "disconnected")
        self.assertIsNone(hw.controller)

    def test_execution_requires_launch_flag_and_calibration(self):
        for verified, allowed in [(False, True), (True, False)]:
            hw = self.make(verified, allowed)
            hw.connect()
            with self.assertRaises(ValueError):
                hw.execute(self.plan())
            self.assertEqual(hw.controller.calls, [])

    def test_stale_plan_start_rejected(self):
        hw = self.make()
        hw.connect()
        hw.controller.motors[0].pos += 0.2
        with self.assertRaisesRegex(ValueError, "differs"):
            hw.execute(self.plan())
        self.assertEqual(hw.controller.calls, [])

    def test_conversion_round_trip(self):
        hw = self.make()
        hw.config["model_sign"] = [-1, 1, -1, 1, 1, 1, -1]
        hw.config["model_offset"] = [0.1, 0.5, 0.2, 0, 0, 0, 0.3]
        np.testing.assert_allclose(hw.to_model(hw.to_motor(HOME)), HOME)

    def test_velocity_mapping_applies_sign_and_gripper_scale_without_position_offsets(self):
        hw = self.make()
        hw.config["model_sign"] = [-1, 1, -1, 1, 1, 1, -1]
        hw.config["model_offset"] = [0.1, 0.5, 0.2, 0, 0, 0, 0.3]
        velocity = np.array([0.1, -0.2, 0.05, 0, -0.1, 0.2, 0.003])
        h = 1e-4
        expected = (hw.to_motor(np.array(HOME) + velocity * h) - hw.to_motor(HOME)) / h
        np.testing.assert_allclose(hw.to_motor_velocity(velocity), expected, atol=1e-10)
        np.testing.assert_array_equal(hw.to_motor_velocity(np.zeros(7)), np.zeros(7))
        np.testing.assert_allclose(hw.to_motor_velocity([0.75] + [0] * 6), [-0.75] + [0] * 6)
        self.assertAlmostEqual(hw.to_motor_velocity([0] * 6 + [0.02])[6], -0.02 / hw.config["gripper_m_per_rad"])
        for bad in ([0] * 6, [0] * 6 + [float("nan")], [MAX_VELOCITY[0] + 0.001] + [0] * 6, [0] * 6 + [MAX_VELOCITY[6] + 0.001]):
            with self.assertRaises(ValueError):
                hw.to_motor_velocity(bad)

    def test_control_deadlines_skip_missed_slots_and_still_reject_overruns(self):
        self.assertAlmostEqual(next_control_tick(10, 10.005, 0.02), 10.02)
        self.assertAlmostEqual(next_control_tick(10, 10.025, 0.02), 10.04)
        self.assertAlmostEqual(next_control_tick(10, 10.087, 0.02), 10.10)
        with self.assertRaisesRegex(RuntimeError, "overrun"):
            next_control_tick(10, 10.151, 0.02)

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_loaded_j3_has_position_support_from_enable_through_startup(self):
        # Illustrative overdamped load, not a validated physical arm model.
        # The old zero-stiffness ramp lets this 0.15 N.m load cross J3's
        # existing 2 mrad feedback allowance before the trajectory starts.
        class LoadedMotor(FakeMotor):
            def __init__(self, index, owner):
                super().__init__(index, owner)
                self.command = (self.pos, 0, 0, 0, 0)
                self.updated = time.monotonic()

            def get_state(self):
                now = time.monotonic()
                remaining = now - self.updated
                self.updated = now
                if self.enabled and self.index == 2:
                    target, _, kp, kd, _ = self.command
                    while remaining > 0:
                        dt = min(remaining, .001)
                        self.pos += dt * (kp * (target - self.pos) - .15) / max(kd, 1)
                        remaining -= dt
                return super().get_state()

            def send_mit(self, *command):
                self.get_state()
                self.command = command
                self.owner.calls.append(("command", self.index, *command))
                if self.index != 2:
                    self.pos = command[0]

        hw = self.make()
        hw.connect()
        motor = LoadedMotor(2, hw.controller)
        motor.reporting = True
        hw.motors[2] = hw.controller.motors[2] = motor
        hw.config["model_offset"][2] = -.010950909636449069
        motor.pos = .0003834952076431364
        start = list(HOME)
        start[2] = float(LOWER[2])
        plan = {**self.plan(), "start": start,
                "frames": [{"t": 0, "q": start}, {"t": .05, "q": start}]}
        hw.execute(plan)
        deadline = time.monotonic() + 3
        while hw.phase not in ("holding", "fault") and time.monotonic() < deadline:
            hw.heartbeat(hw.lease)
            time.sleep(.01)
        self.assertEqual(hw.phase, "holding", hw.error)
        rows = hw.motion_trace()["samples"]
        self.assertTrue(rows)
        self.assertTrue(all(row["actual_position"][2] >= LOWER[2] - .002 for row in rows))
        for joint in range(7):
            calls = [c for c in hw.controller.calls if c[1] == joint]
            enabled = next(i for i, c in enumerate(calls) if c[0] == "enable")
            command = calls[enabled - 1]
            self.assertEqual(command[0], "command")
            self.assertEqual(command[3:], (0., hw.config["kp"][joint], hw.config["kd"][joint], 0.))
        hw.stop()
        hw.worker.join(1)

    def test_start_alignment_collision_stop_and_new_drift_prevent_enable(self):
        for failure in ("collision", "stop", "drift"):
            with self.subTest(failure=failure):
                hw = self.make()
                hw.connect()
                hw.motors[0].pos = .02
                checked = []

                class AlignmentMonitor(ClearMonitor):
                    def initial(self, q, check_abort):
                        check_abort()
                        checked.append(list(q))
                        if .009 < q[0] < .011:
                            if failure == "collision":
                                raise CollisionMonitorError("Startup path collision", q)
                            if failure == "stop":
                                hw.stop()
                            if failure == "drift":
                                hw.motors[0].pos += .002

                with patch("rebot_planner.hardware.CollisionMonitor", AlignmentMonitor):
                    hw.execute(self.plan())
                    hw.worker.join(2)
                self.assertFalse(hw.worker.is_alive())
                self.assertTrue(any(.009 < q[0] < .011 for q in checked))
                self.assertFalse(any(c[0] in ("command", "enable") for c in hw.controller.calls))
                self.assertEqual({c[1] for c in hw.controller.calls if c[0] == "disable"}, set(range(7)))
                if failure == "drift":
                    self.assertIn("Arm moved during startup checks", hw.error)

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_stop_during_preload_prevents_enable(self):
        hw = self.make()
        hw.connect()
        send = hw.motors[0].send_mit
        def preload(*args):
            send(*args)
            hw.stop()
        hw.motors[0].send_mit = preload
        hw.execute(self.plan())
        hw.worker.join(2)
        self.assertFalse(hw.worker.is_alive())
        self.assertFalse(any(c[0] == "enable" for c in hw.controller.calls))
        self.assertEqual({c[1] for c in hw.controller.calls if c[0] == "disable"}, set(range(7)))

    def test_reported_j3_fault_still_rejects_motion_without_changing_calibration(self):
        hw = self.make()
        hw.connect()
        hw.config["model_offset"][2] = -.010950909636449069
        hw.motors[2].pos = -.012101395230174065 - hw.config["model_offset"][2]
        state = hw.read()
        self.assertAlmostEqual(state["measured"][2], -.012101395230174065)
        self.assertIn("J3 is -0.01210", state["pose_warning"])
        with self.assertRaisesRegex(ValueError, "J3 is -0.01210"):
            hw.execute(self.plan())
        self.assertEqual(hw.controller.calls, [])
        self.assertTrue(hw.config["calibration_verified"])
        self.assertEqual(hw.config["model_offset"][2], -.010950909636449069)

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_generated_plan_sends_velocity_and_holds_gains_during_alignment_dwell_and_hold(self):
        hw = self.make()
        hw.connect()
        hw.config["model_sign"] = [-1, 1, 1, 1, 1, 1, -1]
        hw.config["model_offset"] = [0.1, 0, 0, 0, 0, 0, 0.3]
        for motor, raw in zip(hw.motors, hw.to_motor(HOME)):
            motor.pos = float(raw)
        target = np.array(HOME)
        target[0] += 0.02
        target[6] += 0.001
        plan = plan_sequence({"start": HOME, "speed": 1, "steps": [
            {"q": target}, {"kind": "wait", "seconds": 0.1},
        ]}, ClearModel())
        hw.execute(plan)
        deadline = time.monotonic() + 6
        while hw.phase != "holding" and time.monotonic() < deadline:
            hw.heartbeat(hw.lease)
            time.sleep(0.02)
        self.assertEqual(hw.phase, "holding", hw.error)
        hw.stop()
        hw.worker.join(1)
        commands = [c for c in hw.controller.calls if c[0] == "command"]
        for joint in range(7):
            joint_commands = [c for c in commands if c[1] == joint]
            self.assertTrue(all(c[4] == hw.config["kp"][joint] for c in joint_commands))
            self.assertEqual(joint_commands[-1][3], 0)
            if joint in (0, 6):
                self.assertTrue(any(c[3] < 0 for c in joint_commands))
                self.assertTrue(all(c[3] <= 0 for c in joint_commands))
            else:
                self.assertTrue(all(c[3] == 0 for c in joint_commands))
            self.assertTrue(all(c[5] == hw.config["kd"][joint] for c in joint_commands[1:]))
            if joint == 0:
                # J1 friction feedforward follows commanded velocity (raw sign
                # included), is below breakaway, and vanishes at rest.
                self.assertTrue(any(c[6] < 0 for c in joint_commands))
                self.assertTrue(all(c[6] <= 0 and abs(c[6]) <= MOVING_FRICTION_NM[0] + 1e-12
                                    for c in joint_commands))
                self.assertTrue(all(c[6] == 0 for c in joint_commands if c[3] == 0))
            elif joint >= 3:
                self.assertTrue(all(c[6] == 0 for c in joint_commands))
            # Every joint: no friction torque once commanded velocity is zero.
            self.assertTrue(all(c[6] == 0 for c in joint_commands if c[3] == 0))
        self.assertTrue(all(not m.enabled for m in hw.motors))
        self.assertTrue(all(c[4] == 0 for c in hw.hold_commands))
        trace = hw.motion_trace()
        self.assertEqual(trace["friction_feedforward"]["coulomb_nm"][0], MOVING_FRICTION_NM[0])
        self.assertEqual(trace["plan_id"], plan["id"])
        self.assertGreater(trace["summary"]["motion_samples"], 0)
        self.assertTrue(any(r["desired_velocity"][0] > 0 for r in trace["samples"]))
        self.assertTrue(any(r["phase"] == "alignment" for r in trace["samples"]))
        self.assertTrue(any(r["phase"] == "settling" for r in trace["samples"]))
        self.assertEqual(len(trace["summary"]["rms_tracking_error"]), 7)
        self.assertEqual(trace["plan"]["pieces"], plan["pieces"])
        for row in trace["samples"]:
            np.testing.assert_allclose(hw.to_model(row["raw_position"], check_limits=False),
                                       row["actual_position"])
            self.assertEqual(len(row["temperatures_c"]), 7)
            self.assertEqual(len(row["motor_states"]), 7)
            self.assertEqual(row["fault_codes"], [0] * 7)
            self.assertEqual(len(row["motor_commands"]), 7)
            self.assertEqual(len(row["motor_send_times"]), 7)
            self.assertEqual(len(row["feedback_received_time"]), 7)
            prior = row["command_time"]
            for joint, (began, ended) in enumerate(row["motor_send_times"]):
                self.assertGreaterEqual(began, prior)
                self.assertGreaterEqual(ended, began)
                prior = ended
                # Instrumentation describes the actual call and holding gains.
                self.assertIn(("command", joint, *row["motor_commands"][joint]), commands)

    def test_torque_ripple_is_bounded_zero_at_rest_and_disabled_when_stale(self):
        config = {"model_offset": [0.1, 0.2, 0.3, 0, 0, 0, 0], "torque_ripple": {
            "cycles_per_rev": 126, "harmonics": 1, "model_offset": [0.1, 0.2],
            "joints": [{"unsigned_nm": [0., -0.2], "signed_nm": [0.03, 0.]},
                       {"unsigned_nm": [0.1, 0.], "signed_nm": [0., 0.]}]}}
        spec = torque_ripple_spec(config)
        target = np.zeros(7); target[0] = np.pi / 2 / 126  # sin = 1, cos = 0 for J1
        np.testing.assert_array_equal(ripple_feedforward(spec, target, np.zeros(7)), np.zeros(7))
        moving = ripple_feedforward(spec, target, np.full(7, .3))
        self.assertAlmostEqual(moving[0], -0.2, places=6)
        self.assertTrue(np.all(moving[2:] == 0))
        # Signed (friction-like) terms flip with direction; unsigned do not.
        target[0] = 0
        self.assertAlmostEqual(ripple_feedforward(spec, target, np.full(7, .3))[0], 0.03, places=6)
        self.assertAlmostEqual(ripple_feedforward(spec, target, np.full(7, -.3))[0], -0.03, places=6)
        self.assertIsNone(ripple_feedforward(None, target, np.ones(7)).any() or None)
        # A changed encoder zero makes the fitted phase invalid: disabled, not applied.
        stale = {**config, "model_offset": [0.1, 0.25, 0.3, 0, 0, 0, 0]}
        self.assertIsNone(torque_ripple_spec(stale))
        self.assertIsNone(torque_ripple_spec({"model_offset": [0] * 7}))
        bad = json.loads(json.dumps(config)); bad["torque_ripple"]["joints"][0]["unsigned_nm"] = [0., 0.55]
        with self.assertRaisesRegex(ValueError, "within"):
            torque_ripple_spec(bad)
        # The 2026-12-06 measured amplitude (~0.43 N·m) is admitted, and the sum stays clipped.
        measured = json.loads(json.dumps(config)); measured["torque_ripple"]["joints"][0]["unsigned_nm"] = [0., -0.45]
        measured["torque_ripple"]["joints"][0]["signed_nm"] = [0., -0.4]
        target = np.zeros(7); target[0] = np.pi / 2 / 126
        self.assertAlmostEqual(ripple_feedforward(torque_ripple_spec(measured), target, np.full(7, .3))[0], -0.6)

    def test_geometry_pose_projects_only_noise_band_overruns(self):
        from rebot_planner.model import PROFILE
        lower = np.asarray(PROFILE["lower"])
        q = list(lower + .1); q[6] = 0.
        q[2] = lower[2] - .0005
        self.assertEqual(geometry_pose(q, PROFILE)[2], lower[2])
        q[2] = lower[2] - .01
        self.assertEqual(geometry_pose(q, PROFILE)[2], q[2])
        self.assertEqual(geometry_pose(q, PROFILE)[0], q[0])

    def test_moving_friction_is_j1_only_smooth_bounded_and_zero_at_rest(self):
        np.testing.assert_array_equal(moving_friction(np.zeros(7)), np.zeros(7))
        fast = moving_friction(np.full(7, .3))
        self.assertAlmostEqual(fast[0], MOVING_FRICTION_NM[0], places=6)
        self.assertGreater(fast[1], fast[2] * 0)  # J2 Coulomb + viscous
        np.testing.assert_array_equal(fast[3:], np.zeros(4))
        self.assertTrue(np.all(np.abs(moving_friction(np.full(7, 5.))) <= .8 + 1e-12))
        slow_down = moving_friction(np.full(7, -.3))
        # Symmetric except J3, which needs more assist moving negative.
        np.testing.assert_allclose(np.delete(slow_down, 2), -np.delete(fast, 2))
        self.assertAlmostEqual(slow_down[2], -MOVING_FRICTION_NEGATIVE_NM[2], places=6)
        self.assertGreater(MOVING_FRICTION_NEGATIVE_NM[2], MOVING_FRICTION_NM[2])
        # Continuous through a J3 reversal too: both sides vanish at zero velocity.
        j3 = [moving_friction([0, 0, v, *[0.] * 4])[2] for v in np.linspace(-.002, .002, 41)]
        self.assertLess(np.max(np.abs(np.diff(j3))), .03)
        # Continuous through a reversal: no torque step at zero velocity.
        speeds = np.linspace(-.002, .002, 41)
        values = [moving_friction([v, *[0.] * 6])[0] for v in speeds]
        self.assertLess(np.max(np.abs(np.diff(values))), .01)
        self.assertLess(MOVING_FRICTION_NM[0], .8)  # below measured J1 breakaway

    def test_actual_velocity_mapping_has_sign_and_scale_but_no_offsets(self):
        hw = self.make()
        hw.connect()
        hw.config["model_sign"] = [-1, 1, 1, 1, 1, 1, -1]
        hw.config["model_offset"][0] = 0.5
        for motor, raw in zip(hw.motors, hw.to_motor(HOME)):
            motor.pos = float(raw)
        for motor in hw.motors:
            original = motor.get_state
            def state(original=original):
                result = original()
                result.vel = 0.4
                return result
            motor.get_state = state
        hw._feedback()
        np.testing.assert_allclose(hw.actual_velocity,
                                   [-0.4, 0.4, 0.4, 0.4, 0.4, 0.4, -0.4 * hw.config["gripper_m_per_rad"]])

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_high_speed_reference_reaches_motor_commands_and_trace(self):
        hw = self.make()
        hw.connect()
        target = list(HOME)
        target[0] += 0.4
        plan = plan_sequence({"start": HOME, "speed": 10, "steps": [{"q": target}]}, ClearModel())
        hw.execute(plan)
        deadline = time.monotonic() + 6
        while hw.phase != "holding" and time.monotonic() < deadline:
            hw.heartbeat(hw.lease)
            time.sleep(0.02)
        self.assertEqual(hw.phase, "holding", hw.error)
        hw.stop()
        hw.worker.join(1)
        velocities = [c[3] for c in hw.controller.calls if c[:2] == ("command", 0)]
        self.assertGreater(max(velocities), 0.25)
        self.assertLessEqual(max(velocities), 2.5)
        self.assertEqual(velocities[-1], 0)
        trace = hw.motion_trace()
        self.assertEqual(trace["speed"], 10)
        self.assertEqual(trace["hardware"]["kp"], hw.config["kp"])
        self.assertAlmostEqual(max(r["desired_velocity"][0] for r in trace["samples"]), max(velocities))
        self.assertTrue(all(not m.enabled for m in hw.motors))

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_success_holds_and_stop_disables_every_motor(self):
        hw = self.make()
        hw.connect()
        hw.execute(self.plan())
        deadline = time.monotonic() + 2
        while hw.phase != "holding" and time.monotonic() < deadline:
            hw.heartbeat(hw.lease)
            time.sleep(0.03)
        self.assertEqual(hw.phase, "holding", hw.error)
        hw.stop()
        hw.worker.join(1)
        self.assertEqual(hw.phase, "ready", hw.error)
        self.assertTrue(all(not m.enabled for m in hw.motors))
        writes = [c for c in hw.controller.calls if c[0] == "watchdog"]
        self.assertEqual(len(writes), 7)
        self.assertTrue(all(c[2:] == (0x7028, 6000) for c in writes))
        self.assertEqual(sum(c[0] == "disable" for c in hw.controller.calls), 7)

    def test_collision_fault_snapshot_survives_later_telemetry(self):
        checked = list(HOME)
        checked[0] = 0.012

        class FaultMonitor(ClearMonitor):
            def check(self, q):
                raise CollisionMonitorError("Live pose collision: test contact", checked)

        hw = self.make()
        hw.connect()
        with patch("rebot_planner.hardware.CollisionMonitor", FaultMonitor):
            hw.execute({**self.plan(), "id": "failed-plan"})
            hw.worker.join(2)
        snapshot = hw.status()["last_fault"]
        self.assertEqual(snapshot["checked_q"], checked)
        self.assertEqual(snapshot["latest_feedback_q"], HOME)
        self.assertEqual(snapshot["last_commanded_q"], HOME)
        self.assertEqual(snapshot["plan_id"], "failed-plan")
        self.assertTrue(all(not motor.enabled for motor in hw.motors))
        hw.motors[0].pos = 0.1
        self.assertEqual(hw.refresh()["actual"][0], 0.1)
        self.assertEqual(snapshot["latest_feedback_q"][0], HOME[0])
        self.assertEqual(snapshot["checked_q"], checked)

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_feedback_and_temperature_faults_never_enable(self):
        for field, value in [("age", 1), ("temperature", 85), ("fault", 8)]:
            hw = self.make()
            hw.connect()
            setattr(hw.controller, field, value)
            with self.assertRaises(RuntimeError):
                hw.execute(self.plan())
            self.assertFalse(any(c[0] == "enable" for c in hw.controller.calls))

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_heartbeat_loss_disables_every_motor(self):
        hw = self.make()
        hw.connect()
        hw.execute(self.plan())
        time.sleep(0.2)
        hw.last_heartbeat = time.monotonic() - 3
        hw.worker.join(1)
        self.assertEqual(hw.phase, "fault")
        self.assertIn("heartbeat", hw.error)
        self.assertTrue(all(not m.enabled for m in hw.motors))

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_stop_during_mode_setup_prevents_enable(self):
        hw = self.make()
        hw.connect()
        hw.motors[0].ensure_mode = lambda *args: hw.stop()
        hw.execute(self.plan())
        hw.worker.join(1)
        self.assertFalse(any(c[0] == "enable" for c in hw.controller.calls))

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_watchdog_readback_failure_never_enables(self):
        hw = self.make()
        hw.connect()
        hw.controller.bad_watchdog = True
        hw.execute(self.plan())
        hw.worker.join(1)
        self.assertEqual(hw.phase, "fault")
        self.assertIn("watchdog verification", hw.error)
        self.assertFalse(any(c[0] == "enable" for c in hw.controller.calls))

    def test_small_encoder_noise_is_clamped_but_real_limit_errors_rejected(self):
        hw = self.make()
        q = [0, LOWER[1] - 0.0005, LOWER[2] - 0.0001, 0, 0, 0, 0]
        self.assertEqual(hw.to_model(q)[1], LOWER[1])
        q[1] = LOWER[1] - 0.01
        with self.assertRaises(ValueError):
            hw.to_model(q)

    def test_j2_power_on_boundary_reading_is_usable_without_changing_commands(self):
        hw = self.make()
        hw.connect()
        for delta in (-0.0023, -0.00268, -0.003):
            measured = LOWER[1] + delta
            hw.motors[1].pos = measured
            state = hw.read()
            self.assertEqual(state["raw"][1], measured)
            self.assertEqual(state["measured"][1], measured)
            self.assertEqual(state["actual"][1], LOWER[1])
            self.assertEqual(state["pose_warning"], "")
            self.assertEqual(hw.to_model(state["raw"])[1], LOWER[1])
            # Targets do not inherit the feedback allowance.
            target = np.array(HOME)
            target[1] = measured
            with self.assertRaises(ValueError):
                hw.to_motor(target)
        hw.motors[1].pos = LOWER[1] - 0.0031
        self.assertIn("J2", hw.read()["pose_warning"])
        with self.assertRaisesRegex(ValueError, "J2"):
            hw.execute(self.plan())
        self.assertEqual(hw.controller.calls, [])

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_tolerated_boundary_pose_can_plan_and_pass_execution_preflight(self):
        from rebot_planner.server import Application

        hw = self.make()
        hw.connect()
        measured = LOWER[1] - 0.0023009711876511574
        hw.motors[1].pos = measured
        app = Application(hw)
        checked = []

        class Model:
            def tcp(self, q):
                return [0, 0, 0]

            def collision(self, q):
                checked.append(list(q))
                return None

        app.model = lambda _: Model()
        target = list(HOME)
        target[1] = 0
        plan = app.post("/api/plan", {
            "start_source": "live", "speed": 0.45, "obstacles": [],
            "steps": [{"kind": "move", "name": "home", "q": target}],
        })
        # Resting inside the noise band is the arm on its stop: geometry is
        # checked at the stop (operator request 2026-12-02), tracking stays raw.
        self.assertEqual(checked[0][1], LOWER[1])
        self.assertEqual(hw.measured[1], measured)
        self.assertEqual(plan["start"][1], LOWER[1])
        # Capture the worker dispatch without enabling or commanding motors.
        with patch("rebot_planner.hardware.threading.Thread") as worker:
            hw.execute(plan)
            worker.return_value.start.assert_called_once()
        hw.worker = None
        self.assertEqual(hw.controller.calls, [])

    def test_tracking_uses_unclipped_feedback_at_boundary(self):
        hw = self.make()
        hw.connect()
        hw.motors[1].pos = -0.0023
        target = np.array(HOME)
        target[1] = 0.178
        with self.assertRaisesRegex(RuntimeError, "Tracking error"):
            hw._feedback(target)

    def test_boundary_allowance_is_symmetric_and_does_not_expand_other_limits(self):
        from rebot_planner.model import LOWER, UPPER

        hw = self.make()
        for boundary, direction in ((LOWER, -1), (UPPER, 1)):
            q = np.array(HOME)
            q[1] = boundary[1] + direction * 0.0029
            self.assertEqual(hw.to_model(q)[1], boundary[1])
            q[1] = boundary[1] + direction * 0.0031
            with self.assertRaisesRegex(ValueError, "J2"):
                hw.to_model(q)
        for i in (0, 2, 3, 4, 5):
            q = np.array(HOME)
            q[i] = LOWER[i] - 0.0021
            with self.assertRaises(ValueError):
                hw.to_model(q)

    def test_limit_error_identifies_gripper_reference_instead_of_clamping_it(self):
        hw = self.make()
        raw = hw.to_motor(HOME)
        raw[6] = -0.15945731103420258
        with self.assertRaisesRegex(ValueError, r"Gripper J7 maps to -1\.693 mm.*closed-position reference"):
            hw.to_model(raw)
        raw[1] = -0.03
        with self.assertRaisesRegex(ValueError, r"J2 is -0\.03000 rad.*Gripper J7"):
            hw.to_model(raw)

    def test_verified_gripper_reference_round_trips_without_changing_arm_mapping(self):
        hw = self.make()
        closed_motor_position = -0.15945731103420258
        hw.config["model_offset"][6] = -closed_motor_position
        for travel in (0, 0.00005780916459336403, 0.025, 0.05):
            q = np.array(HOME)
            q[6] = travel
            raw = hw.to_motor(q)
            np.testing.assert_array_equal(raw[:6], q[:6])
            np.testing.assert_allclose(hw.to_model(raw), q, atol=1e-15)
            self.assertAlmostEqual(raw[6], closed_motor_position + travel / hw.config["gripper_m_per_rad"])

    def test_closed_gripper_with_negative_motor_reference_connects_without_commands(self):
        closed_motor_position = -0.1594189703464508

        class ClosedGripperController(FakeController):
            def add_robstride_motor(self, motor_id, host, model):
                motor = super().add_robstride_motor(motor_id, host, model)
                if motor_id == 7:
                    motor.pos = closed_motor_position
                return motor

        hw = self.make()
        hw.config["model_offset"][6] = -closed_motor_position
        hw.factory = ClosedGripperController
        status = hw.connect()
        self.assertEqual(status["phase"], "ready")
        self.assertEqual(status["raw"][6], closed_motor_position)
        self.assertEqual(status["actual"][6], 0)
        self.assertEqual(hw.controller.calls, [])

    def test_bad_motor_feedback_is_rejected_before_mapping(self):
        hw = self.make()
        for raw in ([0] * 6, [0] * 8, [0] * 6 + [float("nan")]):
            with self.assertRaisesRegex(ValueError, "seven finite positions"):
                hw.to_model(raw)

    def test_idle_stop_disables_external_enabled_motor_and_disconnect_releases(self):
        hw = self.make()
        hw.connect()
        hw.motors[0].enabled = True
        with self.assertRaisesRegex(ValueError, "already enabled"):
            hw.execute(self.plan())
        hw.stop()
        hw.worker.join(1)
        self.assertFalse(any(m.enabled for m in hw.motors))
        hw.disconnect()
        self.assertEqual(hw.phase, "disconnected")
        self.assertIsNone(hw.controller)

    def test_disconnect_finishes_after_timeout_without_repeating_disable(self):
        hw = self.make()
        hw.connect()
        controller = hw.controller
        release = threading.Event()
        entered = threading.Event()
        original = hw.motors[0].disable

        def slow_disable():
            entered.set()
            release.wait(15)
            original()
            raise RuntimeError("adapter unavailable")

        hw.motors[0].disable = slow_disable
        try:
            state = hw.disconnect()
            self.assertTrue(entered.is_set())
            self.assertEqual(state["phase"], "stopping")
            pending = hw.disconnect_worker
            hw.stop()
            self.assertIs(hw.disconnect_worker, pending)
            with self.assertRaisesRegex(ValueError, "Disconnect is still finishing"):
                hw.connect()
            self.assertIs(hw.controller, controller)
        finally:
            release.set()
            hw.disconnect_worker.join(2)
        self.assertEqual(hw.phase, "disconnected")
        self.assertIsNone(hw.controller)
        self.assertIn("Disable failed:", hw.error)
        self.assertEqual([c for c in controller.calls if c[0] == "disable"],
                         [("disable", i) for i in range(7)])
        hw.disconnect()
        self.assertEqual(len(controller.calls), 7)
        hw.connect()
        self.assertEqual(hw.phase, "ready")
        self.assertFalse(any(m.enabled for m in hw.motors))

    def test_idle_stale_feedback_prevents_capture(self):
        hw = self.make()
        hw.connect()
        hw.controller.age = 1
        self.assertEqual(hw.refresh()["phase"], "fault")
        self.assertIsNone(hw.actual)

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_only_run_owner_can_refresh_heartbeat(self):
        hw = self.make()
        hw.connect()
        result = hw.execute(self.plan())
        before = hw.last_heartbeat
        self.assertNotIn("lease", hw.status())
        with self.assertRaises(ValueError):
            hw.heartbeat("a different browser")
        self.assertEqual(hw.last_heartbeat, before)
        hw.heartbeat(result["lease"])
        hw.stop()
        hw.worker.join(1)

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_late_heartbeat_after_stop_is_harmless_and_cannot_keep_new_run_alive(self):
        hw = self.make()
        hw.connect()
        old_lease = hw.execute(self.plan())["lease"]
        hw.stop()
        hw.worker.join(1)
        before = hw.last_heartbeat
        self.assertEqual(hw.heartbeat(old_lease)["phase"], "ready")
        self.assertEqual(hw.last_heartbeat, before)
        hw.execute(self.plan())
        before = hw.last_heartbeat
        with self.assertRaises(ValueError):
            hw.heartbeat(old_lease)
        self.assertEqual(hw.last_heartbeat, before)
        hw.stop()
        hw.worker.join(1)

    def test_stop_during_preflight_read_prevents_start(self):
        hw = self.make()
        hw.connect()
        original = hw.motors[0].robstride_get_param_f32

        def interrupted_read(*args, **kwargs):
            hw.abort.set()
            return original(*args, **kwargs)

        hw.motors[0].robstride_get_param_f32 = interrupted_read
        with self.assertRaisesRegex(ValueError, "Stopped during"):
            hw.execute(self.plan())
        self.assertIsNone(hw.worker)
        self.assertFalse(any(c[0] == "enable" for c in hw.controller.calls))

    def test_macos_adapter_identity_accepts_ioreg_dictionary_and_rejects_wrong_port(
        self,
    ):
        hw = self.make()
        identity = hw.config["adapter_usb"]
        node = {
            "idVendor": identity["vendor_id"],
            "idProduct": identity["product_id"],
            "locationID": identity["location_id"],
        }
        tree = plistlib.dumps({"IORegistryEntryChildren": [node]})
        with (
            patch("rebot_planner.hardware.sys.platform", "darwin"),
            patch("rebot_planner.hardware.ROOT", Path(self.temp.name)),
            patch("rebot_planner.hardware.subprocess.check_output", return_value=tree),
        ):
            hw._claim_adapter()
            self.assertIsNotNone(hw.bus_lock)
            hw._close()
            hw.config["adapter_usb"]["location_id"] += 1
            with self.assertRaisesRegex(ValueError, "missing, moved, or ambiguous"):
                hw._claim_adapter()

    def test_unverified_read_exposes_raw_not_model_pose(self):
        hw = self.make(False)
        status = hw.connect()
        self.assertIsNone(status["actual"])
        self.assertEqual(len(status["raw"]), 7)


if __name__ == "__main__":
    unittest.main()
