import json
import time
import unittest
from unittest.mock import patch

import numpy as np

from rebot_planner.hardware import moving_friction, ripple_feedforward
from rebot_planner.planning import (WINGMAN_CHANGE_SPEED_M_S, ForceMoveSchedule,
                                   ForceMoveStalled, describe_tool, plan_sequence)
from rebot_planner.motion import derivatives
from tests.test_cartesian_motion import CurvedJointModel
from tests import test_hardware
from tests.test_hardware import ClearMonitor

START = [0, .2, .3, 0, .1, .1, .025]


def force_plan(model, force=5., delta=(.02, 0, 0), **payload):
    return plan_sequence({"start": START, "speed": 10, "ramp": .5, **payload,
                          "steps": [{"kind": "force_xyz", "name": "Pull out", "delta_xyz": list(delta),
                                     "force_n": force}]}, model)


class ForceMovePlanningTests(unittest.TestCase):
    def setUp(self):
        self.model = CurvedJointModel()

    def test_stroke_is_planned_like_delta_xyz_with_jacobian_transpose_torques(self):
        plan = force_plan(self.model)
        self.assertEqual(plan["segments"][0]["method"], "Force move")
        self.assertEqual(plan["segments"][0]["force_n"], 5)
        self.assertEqual(plan["segments"][0]["cartesian"]["delta_xyz"], [.02, 0, 0])
        [move] = plan["force_moves"]
        piece = plan["pieces"][0]
        self.assertEqual((move["start"], move["end"]), (piece["start"], piece["end"]))
        self.assertEqual(move["direction"], [1, 0, 0])
        # tcp = (q0, q1 + q0^2, q2): J^T (F,0,0) = (F, 0, 0, ...) and the
        # unit row maps joint error to TCP travel along the stroke.
        np.testing.assert_allclose(move["torque_nm"][0], [5, 0, 0, 0, 0, 0], atol=1e-4)
        np.testing.assert_allclose(np.asarray(move["unit"]) * 5, move["torque_nm"])
        self.assertEqual(len(move["times"]), len(move["torque_nm"]))
        self.assertTrue(np.all(np.diff(move["times"]) > 0))
        np.testing.assert_allclose(move["progress_m"][0], 0, atol=1e-9)
        np.testing.assert_allclose(move["progress_m"][-1], .02, atol=1e-6)
        self.assertTrue(np.all(np.diff(move["progress_m"]) >= -1e-9))
        # Free-space pushes have the same timing as a Cartesian move.
        plain = plan_sequence({"start": START, "speed": 10, "ramp": .5, "steps": [
            {"kind": "delta_xyz", "delta_xyz": [.02, 0, 0]}]}, self.model)
        self.assertNotIn("force_moves", plain)
        self.assertEqual(plain["duration"], plan["duration"])
        self.assertGreater(.02 * float(derivatives(.5)[0]) / plan["duration"], WINGMAN_CHANGE_SPEED_M_S)

    def test_push_settings_and_motor_ratings(self):
        step = {"kind": "force_xyz", "delta_xyz": [.01, 0, 0]}
        for field in ("force_n", "torque_nm"):
            for bad in (0, -5, "35", True, float("nan"), float("inf"), None):
                with self.subTest(field=field, value=bad), self.assertRaisesRegex(ValueError, field):
                    plan_sequence({"start": START, "steps": [{**step, field: bad}]}, self.model)
        with self.assertRaisesRegex(ValueError, "either force_n or torque_nm"):
            plan_sequence({"start": START, "steps": [{**step, "force_n": 5, "torque_nm": 2}]}, self.model)
        with self.assertRaisesRegex(ValueError, "nonzero"):
            force_plan(self.model, delta=(0, 0, 0))
        # This test arm has a unit lever: 20 N needs 20 N·m on J1 (rated 11).
        with self.assertRaisesRegex(ValueError, "20.000 N·m on J1 .*rated 11 N·m"):
            force_plan(self.model, force=20)
        # A push uses the same stroke range as a relative move.
        plan = force_plan(self.model, delta=(.08, .08, 0), force=.5)
        self.assertEqual(plan["segments"][0]["force_n"], .5)

    def test_torque_and_force_resolve_to_identical_assist_and_report_the_limiting_motor(self):
        # A short lever allows >100 N. J1 has the highest commanded assist,
        # but J4 reaches its (lower) rating first. Signs must be retained.
        unit = np.array([.06, 0., 0., -.04, 0., 0.])
        with patch("rebot_planner.planning.tcp_force_torque", return_value=unit):
            by_force = force_plan(self.model, force=120)
            step = {"kind": "force_xyz", "delta_xyz": [.02, 0, 0], "torque_nm": 7.2}
            by_torque = plan_sequence({"start": START, "steps": [step]}, self.model)
            with self.assertRaisesRegex(ValueError, "J4 .*rated 5 N·m"):
                plan_sequence({"start": START, "steps": [{**step, "torque_nm": 8}]}, self.model)
        for plan in (by_force, by_torque):
            segment, = plan["segments"]
            self.assertAlmostEqual(segment["force_n"], 120)
            self.assertAlmostEqual(segment["max_force_n"], 125)
            self.assertEqual(segment["limiting_joint"], 4)
            np.testing.assert_allclose(segment["peak_assist_nm"], abs(unit) * 120)
            knots = plan["force_moves"][0]["torque_nm"]
            np.testing.assert_allclose(knots, [unit * 120] * len(knots))
        self.assertEqual(by_torque["segments"][0]["torque_nm"], 7.2)
        with patch("rebot_planner.planning.tcp_force_torque", return_value=np.array([.1, 0, 0, 0, 0, 0])):
            at_rating = plan_sequence({"start": START, "steps": [{**step, "torque_nm": 11}]}, self.model)
            self.assertEqual(at_rating["segments"][0]["max_force_n"], 110)


class ToolMismatchMessageTests(unittest.TestCase):
    def test_names_the_carried_and_saved_tools(self):
        self.assertEqual(describe_tool({"tool": "gripper", "tool_scene": None}), "the gripper")
        self.assertEqual(describe_tool({"tool": "wingman", "tool_scene": None}), "no tool on the Wingman")
        docked = {"configuration": "adapter", "attachment": "docked", "loads": {}}
        self.assertEqual(describe_tool({"tool": "wingman", "tool_scene": docked}), "no tool on the Wingman")
        attached = {**docked, "attachment": "attached"}
        self.assertEqual(describe_tool({"tool": "wingman", "tool_scene": attached}), "the bare adapter")


class ForceMoveScheduleTests(unittest.TestCase):
    """J1 alone moves the tool 1 m per rad along the stroke (unit = [1, 0...])."""

    def plan(self, **overrides):
        move = {"start": 0., "end": 1., "force_n": 2.,
                "times": [0., .5, 1.], "torque_nm": [[2.] + [0.] * 5, [3.] + [0.] * 5, [4.] + [0.] * 5],
                "unit": [[1.] + [0.] * 5] * 3, "progress_m": [0., .01, .02],
                "lag_slow_m": .0015, "lag_hold_m": .003, "catch_up_m": .001, "catch_up_rate": 2.,
                "assist_on_m": .0005, "assist_full_m": .002, "assist_rise_s": .4, "assist_fall_s": .1,
                "stall_s": .5, **overrides}
        return {"force_moves": [move]}

    @staticmethod
    def at(lag):
        """(measured, target) with the tool `lag` m behind the command (negative: ahead)."""
        target = np.zeros(7)
        measured = target.copy(); measured[0] = -lag
        return measured, target

    def test_gate_passes_holds_and_slows_with_lag(self):
        forces = ForceMoveSchedule(self.plan())
        self.assertEqual(forces.gate(.5, .02, *self.at(0.)), (0., 1.))
        correction, rate = forces.gate(.5, .02, *self.at(.00225))
        self.assertAlmostEqual(rate, .5)
        self.assertAlmostEqual(correction, .01)
        self.assertEqual(forces.gate(.5, .02, *self.at(.004)), (.02, 0.))
        self.assertAlmostEqual(forces.stats[0]["max_lag_m"], .004)
        self.assertEqual(forces.gate(1.01, .02, *self.at(.004)), (0., 1.))
        self.assertEqual(forces.stats[0]["result"], "completed")
        self.assertIsNone(forces.effort(1.2, *self.at(0.)))

    def test_command_catches_up_to_a_tool_that_ran_ahead_at_a_limited_rate(self):
        forces = ForceMoveSchedule(self.plan())
        # Planned progress at 0.5 s is 10 mm; the tool is at 14 mm (0.7 s): run 2x.
        correction, rate = forces.gate(.5, .02, *self.at(-.004))
        self.assertAlmostEqual(correction, -.02)
        self.assertAlmostEqual(rate, 2.)
        # Never past the point where the command meets the tool.
        correction, rate = forces.gate(.69, .02, *self.at(-.0012))
        self.assertLessEqual(-correction, .02 + 1e-12)
        self.assertGreater(rate, 1.)
        # Small leads are noise: no time change.
        self.assertEqual(forces.gate(.5, .02, *self.at(-.0005)), (0., 1.))

    def test_stall_without_progress_requests_a_hold(self):
        forces = ForceMoveSchedule(self.plan())
        forces.gate(.5, .02, *self.at(.004))
        for _ in range(24):  # 0.48 s held at the same tool position
            forces.gate(.5, .02, *self.at(.004))
        with self.assertRaisesRegex(ForceMoveStalled, "Force move stalled 6.0 mm into its stroke"):
            forces.gate(.5, .04, *self.at(.004))

    def test_progress_resets_the_stall_timer(self):
        forces = ForceMoveSchedule(self.plan())
        # 1.2 s (> stall_s) lagging 2 mm while plan time, and so the tool, creeps on.
        for tick in range(60):
            forces.gate(.2 + tick * .01, .02, *self.at(.002))
        self.assertGreater(forces.stats[0]["held_s"], 0)

    def test_assist_is_proportional_to_lag_and_rate_limited_both_ways(self):
        forces = ForceMoveSchedule(self.plan())
        np.testing.assert_allclose(forces.effort(.5, *self.at(0.)), np.zeros(6))
        levels = [forces.effort(.5, *self.at(.003), dt=.1)[0] / 3 for _ in range(5)]
        np.testing.assert_allclose(levels, [.25, .5, .75, 1, 1])
        # Halfway through the band the target is 0.5: falls at 1 per 0.1 s.
        np.testing.assert_allclose(forces.effort(.5, *self.at(.00125), dt=.02)[0] / 3, .8)
        np.testing.assert_allclose(forces.effort(.5, *self.at(.00125), dt=.1)[0] / 3, .5)
        np.testing.assert_allclose(forces.effort(.5, *self.at(0.), dt=.02)[0] / 3, .3)
        self.assertEqual(forces.dropped, {})

    def test_assist_fades_within_the_stroke_and_never_presses_afterward(self):
        forces = ForceMoveSchedule(self.plan())
        lag = self.at(.003)
        forces.effort(.7, *lag, dt=1.)
        for t, expected in ((.9, 1.), (.95, .5), (.99, .1)):
            self.assertAlmostEqual(forces.effort(t, *lag)[0] / (2 + 2*t), expected)
        self.assertEqual(forces.gate(1., .02, *lag), (0., 1.))
        self.assertIsNone(forces.effort(1., *lag))
        self.assertEqual(forces.stats[0]["result"], "completed")

    def test_guard_gates_without_force_and_stalls_sooner(self):
        forces = ForceMoveSchedule(self.plan(kind="guard", force_n=0., stall_s=.1,
                                             torque_nm=[[0.] * 6] * 3))
        self.assertIsNone(forces.effort(.5, *self.at(.004)))
        forces.gate(.5, .02, *self.at(.004))
        with self.assertRaisesRegex(ForceMoveStalled, "Lift after the tool transfer stalled.*still be latched"):
            for _ in range(10):
                forces.gate(.5, .02, *self.at(.004))

    def test_drops_when_combined_feedforward_exceeds_rated_torque(self):
        forces = ForceMoveSchedule(self.plan(), max_effort=[3.5] * 6)
        lag = self.at(.003)
        self.assertIsNotNone(forces.effort(.3, *lag, feedforward=np.zeros(6), dt=1.))
        self.assertIsNone(forces.effort(.5, *lag, feedforward=np.ones(6), dt=1.))
        self.assertIsNone(forces.effort(.3, *lag, feedforward=np.zeros(6), dt=1.))
        self.assertIn("rated motor torque", forces.dropped[0]["reason"])


class GuardAndDockAxisPlanningTests(unittest.TestCase):
    """A synthetic Cartesian arm with the Wingman tool scenes (no CAD)."""

    def test_return_transfer_records_the_slot_axis_and_guards_the_lift(self):
        from pathlib import Path
        from rebot_planner.tool_loads import tool_context
        from tests.test_removable_tools import DOCK, scene

        shift = np.array([0., 1.5, 0.])  # keep the measured dock pose's TCP within 2 m

        class ToolModel(CurvedJointModel):
            def __init__(self, obstacles=(), tool="wingman", tool_scene=None):
                self.tool, self.tool_scene = tool, tool_scene

            def tcp(self, q):
                return (np.asarray(super().tcp(q)) - shift).tolist()

            def ik_pose(self, target, seed, _offset=None, **limits):
                return super().ik_pose({**target, "xyz": (np.asarray(target["xyz"]) + shift).tolist()},
                                       seed, _offset, **limits)

        loaded, empty = scene(), scene(attachment="docked")
        carry = tool_context("wingman", loaded)
        leave = tool_context("wingman", empty)
        steps = [{"kind": "force_xyz", "name": "Pull out", "delta_xyz": [.01, 0, 0], "force_n": 5, "tool_context": carry},
                 {"kind": "force_xyz", "name": "Push in", "delta_xyz": [-.01, 0, 0], "force_n": 5, "tool_context": carry},
                 {"kind": "move", "name": "Seated: return", "q": list(DOCK), "tool_context": leave},
                 {"kind": "wait", "seconds": .5},
                 {"kind": "delta_xyz", "name": "Lift", "delta_xyz": [0, 0, .02], "tool_context": leave},
                 {"kind": "delta_xyz", "name": "Up more", "delta_xyz": [0, 0, .02], "tool_context": leave}]
        with patch("rebot_planner.planning.RobotModel", ToolModel), patch.object(Path, "is_file", return_value=False):
            plan = plan_sequence({"tool": "wingman", "tool_scene": loaded, "start": list(DOCK),
                                  "speed": 10, "ramp": .5, "steps": steps})
        change, = plan["tool_changes"]
        self.assertEqual(change["tool_scene"]["attachment"], "docked")
        np.testing.assert_allclose(change["axis"], [-1, 0, 0])
        self.assertEqual(change["axis_tolerance_m"], .001)
        np.testing.assert_allclose(change["axis_unit"], [-1, 0, 0, 0, 0, 0], atol=1e-4)
        kinds = [(m["kind"], m["force_n"]) for m in plan["force_moves"]]
        self.assertEqual(kinds, [("force", 5.), ("force", 5.), ("guard", 0.)])
        guard = plan["force_moves"][-1]
        lift = next(s for s in plan["segments"] if s["name"] == "Lift")
        self.assertEqual((guard["start"], guard["end"]), (lift["start"], lift["end"]))
        np.testing.assert_allclose(guard["direction"], [0, 0, 1], atol=1e-9)
        self.assertEqual(guard["stall_s"], 1.5)

        # Changer ratings apply only to the push into the dock and the
        # departure, even across pauses. An unrelated stroke may exceed them.
        transfer = {"kind": "tool_change", "tool_context": leave}
        wait = {"kind": "wait", "seconds": .1}
        def plan_with(steps):
            return plan_sequence({"tool": "wingman", "tool_scene": loaded, "start": list(DOCK),
                                  "speed": 60, "ramp": .5, "steps": steps})
        with patch("rebot_planner.planning.RobotModel", ToolModel), patch.object(Path, "is_file", return_value=False), patch(
                "rebot_planner.planning.tcp_force_torque", return_value=np.array([.05, 0, 0, 0, 0, 0])):
            strong = {**steps[0], "force_n": 110}
            pull = {**steps[0], "tool_context": leave}
            arrival = [strong, steps[1], wait, transfer]
            plan = plan_with([*arrival, wait, pull])
            self.assertEqual(plan["segments"][0]["force_n"], 110)
            peaks = [.01 * float(derivatives(.5)[0]) / (m["end"] - m["start"]) for m in plan["force_moves"]]
            self.assertGreater(peaks[0], WINGMAN_CHANGE_SPEED_M_S)
            self.assertLessEqual(max(peaks[1:]), WINGMAN_CHANGE_SPEED_M_S + 1e-9)
            with self.assertRaisesRegex(ValueError, "Wingman automatic tool changes"):
                plan_with([strong, {**steps[1], "force_n": 110}, transfer])
            del pull["force_n"]
            with self.assertRaisesRegex(ValueError, "Wingman automatic tool changes"):
                plan_with([*arrival, wait, {**pull, "torque_nm": 5.5}])
            # After an intervening actual joint move, no unrelated axis check
            # can be attached to a transfer, explicit or legacy.
            for tail in ([{**steps[2], "tool_context": carry}, transfer], [steps[2]]):
                [change] = plan_with([strong, *tail])["tool_changes"]
                self.assertNotIn("axis_unit", change)


class ForceMoveHardwareTests(unittest.TestCase):
    # Reuse the fake-controller fixture without re-running its own tests.
    fixture = test_hardware.HardwareTests
    setUp, make, tearDown = fixture.setUp, fixture.make, fixture.tearDown

    def run_stroke(self, stuck_ticks, stall_s=None):
        """Execute a 10 mm force move whose J1 sticks for `stuck_ticks` sends."""
        hw = self.make()
        hw.connect()
        for motor, raw in zip(hw.motors, hw.to_motor(START)):
            motor.pos = float(raw)
        start = list(hw.read()["actual"])
        plan = json.loads(json.dumps(plan_sequence({"start": start, "speed": 10, "ramp": .5, "steps": [
            {"kind": "force_xyz", "delta_xyz": [.01, 0, 0], "force_n": 2},
            {"kind": "wait", "seconds": .1}]}, CurvedJointModel())))
        if stall_s is not None:
            plan["force_moves"][0]["stall_s"] = stall_s
        joint = hw.motors[0]
        rest, send, left = joint.pos, joint.send_mit, [stuck_ticks]

        def sticky(pos, *args):
            send(pos, *args)
            if abs(pos - rest) > 1e-4 and left[0] > 0:  # the stroke has begun: resist it
                left[0] -= 1
                joint.pos = rest
        joint.send_mit = sticky
        hw.execute(plan)
        deadline = time.monotonic() + 15
        while hw.phase not in ("holding", "support_hold") and time.monotonic() < deadline:
            hw.heartbeat(hw.lease)
            time.sleep(.02)
        return hw, plan

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_stroke_waits_for_a_resisted_tool_and_assists_only_while_it_lags(self):
        hw, plan = self.run_stroke(stuck_ticks=40)
        self.assertEqual(hw.phase, "holding", hw.error)
        hw.stop()
        hw.worker.join(1)
        self.assertTrue(all(c[4] == 0 for c in hw.hold_commands))
        trace = hw.motion_trace()
        record = trace["force_moves"]
        self.assertEqual(record["planned"][0]["force_n"], 2)
        self.assertEqual(record["dropped"], {})
        [stroke] = record["strokes"]
        # Command never ran more than the hold lag (plus one tick of motion) ahead of the stuck tool.
        self.assertGreater(stroke["max_lag_m"], record["planned"][0]["lag_slow_m"])
        self.assertLess(stroke["max_lag_m"], record["planned"][0]["lag_hold_m"] + .002)
        self.assertGreater(stroke["held_s"], .3)
        self.assertGreater(stroke["peak_assist"], .5)
        rows = [r for r in trace["samples"] if r["phase"] == "motion"]
        # Plan time stood still while the tool was held, so the run outlasted the plan.
        self.assertGreater(rows[-1]["wall_time"] - rows[0]["wall_time"], plan["duration"] + .3)
        pushed = [r for r in rows if abs(r["force_nm"][0]) > 1e-9]
        self.assertTrue(pushed)
        self.assertTrue(all(r["force_nm"][0] > 0 for r in pushed))  # along the stroke only
        self.assertGreater(max(r["force_nm"][0] for r in pushed), 1.)
        self.assertEqual(stroke["result"], "completed")
        sign = hw.config["model_sign"]
        for row in trace["samples"]:
            target, velocity = np.asarray(row["desired_position"]), np.asarray(row["desired_velocity"])
            feedforward = moving_friction(velocity) + ripple_feedforward(hw.ripple_spec, target, velocity)
            for joint in range(6):
                expected = (row["force_nm"][joint] + feedforward[joint]) * sign[joint]
                self.assertAlmostEqual(row["motor_commands"][joint][4], expected, places=9)
        self.assertTrue(all(r["force_nm"] == [0.] * 7 for r in trace["samples"] if r["phase"] == "settling"))
        np.testing.assert_allclose(trace["samples"][-1]["actual_position"][0], plan["pieces"][-1]["q1"][0], atol=1e-6)

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_unresisted_stroke_gets_no_assist(self):
        hw, plan = self.run_stroke(stuck_ticks=0)
        self.assertEqual(hw.phase, "holding", hw.error)
        hw.stop()
        hw.worker.join(1)
        trace = hw.motion_trace()
        self.assertTrue(all(r["force_nm"] == [0.] * 7 for r in trace["samples"]))
        self.assertEqual(trace["force_moves"]["strokes"][0]["held_s"], 0)
        self.assertEqual(trace["force_moves"]["strokes"][0]["result"], "completed")

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_stalled_stroke_becomes_a_powered_hold(self):
        hw, plan = self.run_stroke(stuck_ticks=10 ** 6, stall_s=.3)
        self.assertEqual(hw.phase, "support_hold", hw.error)
        self.assertIn("Force move stalled", hw.support_reason)
        self.assertTrue(all(m.enabled for m in hw.motors[:6]))
        hw.stop()
        hw.worker.join(1)


if __name__ == "__main__":
    unittest.main()
