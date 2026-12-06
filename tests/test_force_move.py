import json
import time
import unittest
from unittest.mock import patch

import numpy as np

from rebot_planner.hardware import moving_friction, ripple_feedforward
from rebot_planner.planning import (FORCE_MOVE_MAX_FORCE_N, FORCE_MOVE_MAX_SPEED_M_S, ForceMoveSchedule,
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
        # Peak tool speed within TripleA's 20 mm/s default tool-change speed.
        peak = .02 * float(derivatives(.5)[0]) / (move["end"] - move["start"])
        self.assertLessEqual(peak, FORCE_MOVE_MAX_SPEED_M_S + 1e-9)
        self.assertNotIn("force_moves", plan_sequence({"start": START, "steps": [
            {"kind": "delta_xyz", "delta_xyz": [.02, 0, 0]}]}, self.model))

    def test_force_stroke_and_joint_effort_limits(self):
        for force in (0, -5, FORCE_MOVE_MAX_FORCE_N + 1):
            with self.assertRaisesRegex(ValueError, "Force"):
                force_plan(self.model, force=force)
        for force in ("35", True):
            with self.assertRaisesRegex(ValueError, "Force must be numeric"):
                force_plan(self.model, force=force)
        with self.assertRaisesRegex(ValueError, "limited to 100 mm"):
            force_plan(self.model, delta=(.08, .08, 0))
        with self.assertRaisesRegex(ValueError, "nonzero"):
            force_plan(self.model, delta=(0, 0, 0))
        # This test arm has a unit lever: 20 N needs 20 N·m on J1 (rated 11).
        with self.assertRaisesRegex(ValueError, "Force move needs 20.0 N·m on J1"):
            force_plan(self.model, force=20)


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
        move = {"start": 0., "end": 1., "force_n": 2., "seat": True,
                "times": [0., .5, 1.], "torque_nm": [[2.] + [0.] * 5, [3.] + [0.] * 5, [4.] + [0.] * 5],
                "unit": [[1.] + [0.] * 5] * 3, "progress_m": [0., .01, .02],
                "lag_slow_m": .0015, "lag_hold_m": .003, "catch_up_m": .001, "catch_up_rate": 2.,
                "assist_on_m": .0005, "assist_full_m": .002, "assist_rise_s": .4, "assist_fall_s": .1,
                "stall_s": .5, "seat_tolerance_m": .0007, "seat_confirm_s": .1, "release_s": .2,
                "release_settle_s": .1, "rebound_m": .001, **overrides}
        return {"force_moves": [move]}

    @staticmethod
    def at(lag):
        """(measured, target) with the tool `lag` m behind the command (negative: ahead)."""
        target = np.zeros(7)
        measured = target.copy(); measured[0] = -lag
        return measured, target

    def test_gate_passes_holds_and_slows_with_lag(self):
        forces = ForceMoveSchedule(self.plan(seat=False))
        self.assertEqual(forces.gate(.5, .02, *self.at(0.)), (0., 1.))
        correction, rate = forces.gate(.5, .02, *self.at(.00225))
        self.assertAlmostEqual(rate, .5)
        self.assertAlmostEqual(correction, .01)
        self.assertEqual(forces.gate(.5, .02, *self.at(.004)), (.02, 0.))
        self.assertAlmostEqual(forces.stats[0]["max_lag_m"], .004)
        # A guard-style (seat False) stroke ends at its planned end.
        self.assertEqual(forces.gate(1.01, .02, *self.at(.004)), (0., 1.))
        self.assertEqual(forces.stats[0]["result"], "completed")
        self.assertIsNone(forces.lag(1.2, *self.at(0.)))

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

    def run_to_end(self, forces, lags, dt=.02):
        """Drive the stroke to its end, then hold plan time there with the given tool lags."""
        forces.gate(.99, dt, *self.at(0.))
        log = []
        for lag in lags:
            correction, rate = forces.gate(1. + dt, dt, *self.at(lag))
            log.append((correction, rate, forces.state[0]["phase"],
                        forces.effort(1. + dt - correction, *self.at(lag), dt=dt)))
        return log

    def test_seat_move_holds_its_end_until_seated_then_releases_gradually(self):
        forces = ForceMoveSchedule(self.plan())
        # 0.2 s short (pressing harder), 0.1 s seated, 0.3 s release+settle.
        log = self.run_to_end(forces, [.002] * 10 + [.0002] * 25)
        phases = [entry[2] for entry in log]
        done = phases.index("done")
        for correction, rate, phase, _ in log[:done + 1]:
            self.assertAlmostEqual(correction, .02)  # plan time pinned at the end
            self.assertEqual(rate, 0.)
        self.assertEqual(log[done + 1][:2], (0., 1.))  # then the plan continues
        self.assertEqual(phases[0], "seat")
        self.assertIn("release", phases)
        self.assertEqual(phases[-1], "done")
        assist = [e[3][0] / 4 if e[3] is not None else 0. for e in log[:done + 1]]
        self.assertGreater(max(assist[:10]), .45)        # kept building while short of the seat
        release = [a for a, e in zip(assist, log) if e[2] == "release"]
        self.assertGreater(len(release), 5)
        self.assertTrue(all(b <= a + 1e-12 for a, b in zip(release, release[1:])))
        self.assertLess(release[-1], .05)
        self.assertEqual(forces.stats[0]["result"], "seated")
        self.assertEqual(forces.gate(1.2, .02, *self.at(0.)), (0., 1.))  # the plan continues

    def test_seat_not_reached_requests_a_hold(self):
        forces = ForceMoveSchedule(self.plan())
        with self.assertRaisesRegex(ForceMoveStalled, "did not reach the end of its stroke: tool 2.0 mm short"):
            self.run_to_end(forces, [.002] * 40)
        self.assertEqual(forces.stats[0]["result"], "not seated")

    def test_spring_back_during_release_requests_a_hold(self):
        forces = ForceMoveSchedule(self.plan())
        with self.assertRaisesRegex(ForceMoveStalled, "sprang back 1.5 mm"):
            self.run_to_end(forces, [.0002] * 8 + [.0015] * 5)
        self.assertEqual(forces.stats[0]["result"], "seat did not hold")

    def test_guard_gates_without_force_and_stalls_sooner(self):
        forces = ForceMoveSchedule(self.plan(kind="guard", force_n=0., seat=False, stall_s=.1,
                                             torque_nm=[[0.] * 6] * 3))
        self.assertIsNone(forces.effort(.5, *self.at(.004)))
        forces.gate(.5, .02, *self.at(.004))
        with self.assertRaisesRegex(ForceMoveStalled, "Lift after the tool transfer stalled.*still be latched"):
            for _ in range(10):
                forces.gate(.5, .02, *self.at(.004))

    def test_drops_when_gravity_plus_force_exceeds_rated_torque(self):
        forces = ForceMoveSchedule(self.plan(), max_effort=[3.5] * 6)
        lag = self.at(.003)
        self.assertIsNotNone(forces.effort(.3, *lag, gravity=np.zeros(6), dt=1.))
        self.assertIsNone(forces.effort(.5, *lag, gravity=np.ones(6), dt=1.))
        self.assertIsNone(forces.effort(.3, *lag, gravity=np.zeros(6), dt=1.))
        self.assertIn("rated motor torque", forces.dropped[0]["reason"])


class PressToSeatScheduleTests(unittest.TestCase):
    """Unit lever on J1; press torque = axial [4] + a downward part on J2."""

    def plan(self, **overrides):
        return ForceMoveScheduleTests().plan(**{
            "press": True, "press_torque_nm": [4., 1., 0., 0., 0., 0.], "press_hold_s": .2,
            "press_confirm_s": .1, "press_stop_m": .0001, "press_max_depth_m": .0025,
            "reference_margin_m": .0003, "reference_change": 0, **overrides})

    @staticmethod
    def at(depth):
        return ForceMoveScheduleTests.at(-depth)

    def press(self, forces, depths, dt=.02):
        forces.gate(.99, dt, *self.at(0.))
        log = []
        for depth in depths:
            correction, rate = forces.gate(1. + dt, dt, *self.at(depth))
            tau = forces.effort(1. + dt - correction, *self.at(depth), dt=dt)
            log.append((correction, forces.state[0]["phase"], tau))
        return log

    def test_full_press_with_down_force_then_seated_at_the_pickup_depth(self):
        forces = ForceMoveSchedule(self.plan())
        forces.record_reference(0, [.0008, 0, 0, 0, 0, 0, 0])  # latched tool sat 0.8 mm deep
        log = self.press(forces, [.0006] * 60)
        phases = [e[1] for e in log]
        self.assertIn("release", phases)
        self.assertEqual(phases[-1], "done")
        done = phases.index("done")
        self.assertTrue(all(abs(e[0] - .02) < 1e-12 for e in log[:done + 1]))  # plan time pinned
        # Full press although the tool is already past the stroke end (no lag).
        np.testing.assert_allclose(max((e[2] for e in log if e[2] is not None), key=lambda t: t[0]),
                                   [4, 1, 0, 0, 0, 0])
        # The downward part ramps in from zero.
        self.assertAlmostEqual(log[0][2][1], .02 / .4)
        stats = forces.stats[0]
        self.assertEqual(stats["result"], "seated")
        self.assertAlmostEqual(stats["reference_depth_m"], .0008)
        self.assertAlmostEqual(stats["required_depth_m"], .0005)

    def test_stopped_short_of_the_pickup_depth_holds_with_both_depths(self):
        forces = ForceMoveSchedule(self.plan())
        forces.record_reference(0, [.0008, 0, 0, 0, 0, 0, 0])
        with self.assertRaisesRegex(ForceMoveStalled, r"stopped at \+0.3 mm under the full 2 N; it needs "
                                                      r"\+0.5 mm \(the latched tool's depth at pickup\)"):
            self.press(forces, [.0003] * 60)
        self.assertEqual(forces.stats[0]["result"], "not seated")

    def test_without_a_pickup_reference_the_stroke_end_is_required(self):
        forces = ForceMoveSchedule(self.plan(reference_change=None))
        self.press(forces, [-.0005] * 60)
        self.assertEqual(forces.stats[0]["result"], "seated")
        self.assertAlmostEqual(forces.stats[0]["required_depth_m"], -.0007)

    def test_spring_back_is_measured_from_the_pressed_depth(self):
        forces = ForceMoveSchedule(self.plan(reference_change=None))
        with self.assertRaisesRegex(ForceMoveStalled, r"sprang back 1.2 mm from \+0.6 mm"):
            log = self.press(forces, [.0006] * 40)
            self.assertEqual(log[-1][1], "release")
            self.press(forces, [-.0006] * 5)
        self.assertEqual(forces.stats[0]["result"], "seat did not hold")

    def test_no_holder_stop_holds_instead_of_pressing_on(self):
        forces = ForceMoveSchedule(self.plan())
        with self.assertRaisesRegex(ForceMoveStalled, "ran 3.0 mm past the stroke end"):
            self.press(forces, [.003])
        self.assertEqual(forces.stats[0]["result"], "no stop")

    def test_press_may_exceed_rated_torque_within_the_press_envelope_for_a_limited_time(self):
        envelope = {"press_limit_nm": [11., 11., 11., 8., 5., 5.], "rated_limit_nm": [3.5] * 6, "press_peak_max_s": .3}
        # Seats before the cap: above rated (4 > 3.5 on J1) but inside the press envelope, never dropped.
        forces = ForceMoveSchedule(self.plan(reference_change=None, **envelope), max_effort=[3.5] * 6)
        self.press(forces, [.0002] * 60)
        self.assertEqual(forces.stats[0]["result"], "seated")
        self.assertEqual(forces.dropped, {})
        self.assertGreater(forces.stats[0]["over_rated_s"], 0)
        self.assertLessEqual(forces.stats[0]["over_rated_s"], .3 + 1e-9)
        # Not seated in time: the over-rated press ends in a hold.
        forces = ForceMoveSchedule(self.plan(reference_change=None, press_hold_s=1., **envelope), max_effort=[3.5] * 6)
        with self.assertRaisesRegex(ForceMoveStalled, "above its rated torque for 0.3 s without the tool seating"):
            self.press(forces, [.0002] * 80)
        # Beyond the press envelope the press is dropped (and then times out as a hold).
        tight = {**envelope, "press_limit_nm": [3.8] * 6}
        forces = ForceMoveSchedule(self.plan(reference_change=None, **tight), max_effort=[3.5] * 6)
        self.press(forces, [.0002] * 30)
        self.assertIn("press peak envelope", forces.dropped[0]["reason"])
        # A drop during the stroke leaves the press available.
        forces = ForceMoveSchedule(self.plan(reference_change=None, **{**envelope, "press_peak_max_s": 1.}),
                                   max_effort=[2.5] * 6)
        self.assertIsNone(forces.effort(.5, *ForceMoveScheduleTests.at(.003), dt=1.))
        self.assertFalse(forces.dropped[0]["press"])
        self.press(forces, [.0002] * 60)
        self.assertEqual(forces.stats[0]["result"], "seated")

    def test_still_moving_deeper_keeps_pressing(self):
        forces = ForceMoveSchedule(self.plan(reference_change=None))
        log = self.press(forces, [.00003 * i for i in range(40)])  # creeping 1.5 mm/s
        self.assertTrue(all(e[1] == "seat" for e in log))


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
        kinds = [(m["kind"], m["seat"], m["force_n"]) for m in plan["force_moves"]]
        self.assertEqual(kinds, [("force", True, 5.), ("force", True, 5.), ("guard", False, 0.)])
        guard = plan["force_moves"][-1]
        lift = next(s for s in plan["segments"] if s["name"] == "Lift")
        self.assertEqual((guard["start"], guard["end"]), (lift["start"], lift["end"]))
        np.testing.assert_allclose(guard["direction"], [0, 0, 1], atol=1e-9)
        self.assertEqual(guard["stall_s"], 1.5)

    def test_press_move_carries_down_force_and_the_pickup_reference(self):
        from pathlib import Path
        from rebot_planner.planning import PRESS_DOWN_N
        from rebot_planner.tool_loads import tool_context
        from tests.test_removable_tools import DOCK, scene
        shift = np.array([0., 1.5, 0.])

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
        steps = [{"kind": "move", "name": "Seated: pick up", "q": list(DOCK), "tool_context": carry},
                 {"kind": "force_xyz", "name": "Pull out", "delta_xyz": [.01, 0, 0], "force_n": 5, "tool_context": carry},
                 {"kind": "force_xyz", "name": "Push in", "delta_xyz": [-.01, 0, 0], "force_n": 5, "press": True,
                  "tool_context": carry}]
        with patch("rebot_planner.planning.RobotModel", ToolModel), patch.object(Path, "is_file", return_value=False):
            plan = plan_sequence({"tool": "wingman", "tool_scene": empty, "start": list(DOCK),
                                  "speed": 10, "ramp": .5, "steps": steps})
            with self.assertRaisesRegex(ValueError, "Press to seat must be true or false"):
                plan_sequence({"tool": "wingman", "tool_scene": empty, "start": list(DOCK), "speed": 10,
                               "steps": [*steps[:2], {**steps[2], "press": "yes"}]})
        pull, push = plan["force_moves"]
        self.assertNotIn("press", pull)
        self.assertTrue(push["press"])
        self.assertEqual(push["reference_change"], 0)
        self.assertEqual(plan["tool_changes"][0]["tool_scene"]["attachment"], "attached")
        # J^T (F d + down): -5 N on J1 along -x, and the downward part on z (J3).
        np.testing.assert_allclose(push["press_torque_nm"], [-5, 0, -PRESS_DOWN_N, 0, 0, 0], atol=1e-4)
        self.assertTrue(next(s for s in plan["segments"] if s["name"] == "Push in")["press"])
        # A separate press force uses the press envelope (J1-J3 11 N·m here); the stroke keeps force_n.
        def press_plan(**extra):
            with patch("rebot_planner.planning.RobotModel", ToolModel), patch.object(Path, "is_file", return_value=False):
                return plan_sequence({"tool": "wingman", "tool_scene": empty, "start": list(DOCK), "speed": 10,
                                      "steps": [*steps[:2], {**steps[2], **extra}]})
        heavy = press_plan(press_force_n=9)["force_moves"][1]
        self.assertEqual(heavy["press_force_n"], 9)
        np.testing.assert_allclose(heavy["press_torque_nm"], [-9, 0, -PRESS_DOWN_N, 0, 0, 0], atol=1e-4)
        np.testing.assert_allclose(heavy["torque_nm"][0], [-5, 0, 0, 0, 0, 0], atol=1e-4)
        self.assertEqual(heavy["press_limit_nm"], [11, 11, 11, 8, 5, 5])
        with self.assertRaisesRegex(ValueError, r"Press to seat needs 12.0 N·m on J1 \(press limit 11\)"):
            press_plan(press_force_n=12)
        for bad in ("9", True):
            with self.assertRaisesRegex(ValueError, "Press force must be numeric"):
                press_plan(press_force_n=bad)

    def test_force_move_ending_where_the_tool_is_returned_presses_automatically(self):
        from pathlib import Path
        from rebot_planner.tool_loads import tool_context
        from tests.test_removable_tools import DOCK, scene
        shift = np.array([0., 1.5, 0.])

        class ToolModel(CurvedJointModel):
            def __init__(self, obstacles=(), tool="wingman", tool_scene=None):
                self.tool, self.tool_scene = tool, tool_scene

            def tcp(self, q):
                return (np.asarray(super().tcp(q)) - shift).tolist()

            def ik_pose(self, target, seed, _offset=None, **limits):
                return super().ik_pose({**target, "xyz": (np.asarray(target["xyz"]) + shift).tolist()},
                                       seed, _offset, **limits)

        loaded, empty = scene(), scene(attachment="docked")
        carry, leave = tool_context("wingman", loaded), tool_context("wingman", empty)

        def plan(press=None, between=()):
            push = {"kind": "force_xyz", "name": "Push in", "delta_xyz": [-.01, 0, 0], "force_n": 5,
                    "tool_context": carry, **({} if press is None else {"press": press})}
            steps = [{"kind": "move", "name": "Seated: pick up", "q": list(DOCK), "tool_context": carry},
                     {"kind": "force_xyz", "name": "Pull out", "delta_xyz": [.01, 0, 0], "force_n": 5,
                      "tool_context": carry},
                     push, *between,
                     {"kind": "move", "name": "Seated: return", "q": list(DOCK), "tool_context": leave},
                     {"kind": "delta_xyz", "name": "Lift", "delta_xyz": [0, 0, .02], "tool_context": leave}]
            with patch("rebot_planner.planning.RobotModel", ToolModel), \
                    patch.object(Path, "is_file", return_value=False):
                return plan_sequence({"tool": "wingman", "tool_scene": empty, "start": list(DOCK),
                                      "speed": 10, "ramp": .5, "steps": steps})

        # Like the cycle project: overtravel, a pause and back-off before the return.
        between = [{"kind": "delta_xyz", "name": "Overtravel", "delta_xyz": [-.001, 0, 0], "tool_context": carry},
                   {"kind": "wait", "seconds": .5},
                   {"kind": "delta_xyz", "name": "Back off", "delta_xyz": [.001, 0, 0], "tool_context": carry}]
        for extra in ((), between):
            pull, push, guard = plan(between=extra)["force_moves"]
            self.assertNotIn("press", pull)  # ends in free air, no return there
            self.assertTrue(push["press"] and push["press_auto"])
            self.assertEqual(push["reference_change"], 0)
            self.assertEqual(guard["kind"], "guard")
        segment = next(s for s in plan()["segments"] if s["name"] == "Push in")
        self.assertEqual(segment["press"], "auto")
        # A plain Delta XYZ pull-out after the pickup is the user's stroke, not a guard.
        with patch("rebot_planner.planning.RobotModel", ToolModel), \
                patch.object(Path, "is_file", return_value=False):
            plain = plan_sequence({"tool": "wingman", "tool_scene": empty, "start": list(DOCK), "speed": 10,
                                   "steps": [{"kind": "move", "name": "Seated: pick up", "q": list(DOCK),
                                              "tool_context": carry},
                                             {"kind": "delta_xyz", "name": "Slide out", "delta_xyz": [.01, 0, 0],
                                              "tool_context": carry}]})
        self.assertNotIn("force_moves", plain)
        # Off overrides; On stays explicit.
        self.assertNotIn("press", plan(press=False)["force_moves"][1])
        on = plan(press=True)["force_moves"][1]
        self.assertTrue(on["press"])
        self.assertNotIn("press_auto", on)


class ForceMoveHardwareTests(unittest.TestCase):
    # Reuse the fake-controller fixture without re-running its own tests.
    fixture = test_hardware.HardwareTests
    setUp, make, tearDown = fixture.setUp, fixture.make, fixture.tearDown

    def run_stroke(self, stuck_ticks, stall_s=None, wall_m=None, press=False):
        """Execute a 10 mm force move whose J1 (the stroke joint) sticks for `stuck_ticks`
        sends, or cannot pass `wall_m` of travel (a holder that blocks the seat)."""
        hw = self.make()
        hw.connect()
        for motor, raw in zip(hw.motors, hw.to_motor(START)):
            motor.pos = float(raw)
        start = list(hw.read()["actual"])
        plan = json.loads(json.dumps(plan_sequence({"start": start, "speed": 10, "ramp": .5, "steps": [
            {"kind": "force_xyz", "delta_xyz": [.01, 0, 0], "force_n": 2, **({"press": True} if press else {})},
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
            if wall_m is not None:
                sign = hw.config["model_sign"][0]
                joint.pos = rest + sign * min(sign * (joint.pos - rest), wall_m)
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
        self.assertEqual(stroke["result"], "seated")
        self.assertGreater(stroke["seat_s"], .5)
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
    def test_press_to_seat_presses_down_and_along_then_releases(self):
        hw, plan = self.run_stroke(stuck_ticks=0, press=True)
        self.assertEqual(hw.phase, "holding", hw.error)
        hw.stop()
        hw.worker.join(1)
        self.assertTrue(all(c[4] == 0 for c in hw.hold_commands))
        trace = hw.motion_trace()
        stroke = trace["force_moves"]["strokes"][0]
        self.assertEqual(stroke["result"], "seated")
        self.assertIsNone(stroke["reference_depth_m"])  # no pickup in this run
        press = np.asarray(plan["force_moves"][0]["press_torque_nm"])
        np.testing.assert_allclose(press, [2, 0, -10, 0, 0, 0], atol=1e-4)
        peak = max(trace["samples"], key=lambda r: -r["force_nm"][2])
        np.testing.assert_allclose(peak["force_nm"][:6], press, atol=1e-6)  # full press reached
        end = plan["force_moves"][0]["end"]
        pressing = [r for r in trace["samples"] if abs(r["force_nm"][2]) > 1e-9]
        self.assertTrue(all(abs(r["trajectory_time"] - end) < 1e-6 for r in pressing))
        self.assertTrue(all(r["force_nm"] == [0.] * 7 for r in trace["samples"] if r["phase"] == "settling"))

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_unresisted_stroke_gets_no_assist(self):
        hw, plan = self.run_stroke(stuck_ticks=0)
        self.assertEqual(hw.phase, "holding", hw.error)
        hw.stop()
        hw.worker.join(1)
        trace = hw.motion_trace()
        self.assertTrue(all(r["force_nm"] == [0.] * 7 for r in trace["samples"]))
        self.assertEqual(trace["force_moves"]["strokes"][0]["held_s"], 0)
        self.assertEqual(trace["force_moves"]["strokes"][0]["result"], "seated")

    @patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor)
    def test_stroke_blocked_short_of_its_end_never_continues(self):
        hw, plan = self.run_stroke(stuck_ticks=0, stall_s=.3, wall_m=.009)
        self.assertEqual(hw.phase, "support_hold", hw.error)
        self.assertIn("did not reach the end of its stroke: tool 1.0 mm short", hw.support_reason)
        self.assertTrue(all(m.enabled for m in hw.motors[:6]))
        trace = hw.motion_trace()
        self.assertEqual(trace["force_moves"]["strokes"][0]["result"], "not seated")
        # The following pause was never reached: plan time stayed at the stroke end.
        end = plan["force_moves"][0]["end"]
        self.assertTrue(all(r["trajectory_time"] <= end + 1e-9 for r in trace["samples"]))
        hw.stop()
        hw.worker.join(1)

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
