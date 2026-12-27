import json
import subprocess
import unittest
import numpy as np

from rebot_planner.model import HOME, LOWER, UPPER, ROOT
from rebot_planner.motion import PEAKS, motion_limits, edge_timing, septic, derivatives
from rebot_planner.planning import plan_sequence, plan_start_alignment, sample_plan_derivatives
from rebot_planner.trace import MotionTrace


class ClearModel:
    def collision(self, q):
        return None

    def tcp(self, q):
        return [0, 0, 0]


class MotionTests(unittest.TestCase):
    def test_cruise_law_is_smooth_and_bounded(self):
        from rebot_planner.motion import CRUISE_PEAKS, cruise
        for a in (.05, .2, .5):
            u = np.linspace(0, 1, 4001)
            s, v, acc, j = np.array([cruise(x, a) for x in u]).T
            np.testing.assert_allclose([s[0], s[-1], v[0], v[-1], acc[0], acc[-1], j[0], j[-1]],
                                       [0, 1, 0, 0, 0, 0, 0, 0], atol=1e-9)
            for value, slope in ((s, v), (v, acc), (acc, j)):
                np.testing.assert_allclose(np.gradient(value, u)[2:-2], slope[2:-2],
                                           atol=.02 * max(1, abs(slope).max()))
            self.assertAlmostEqual(v.max(), 1 / (1 - a))
            self.assertLessEqual(abs(acc).max(), CRUISE_PEAKS[0] / (a * (1 - a)) + 1e-9)
            self.assertLessEqual(abs(j).max(), CRUISE_PEAKS[1] / (a**2 * (1 - a)) + 1e-9)

    def test_start_alignment_stays_on_line_with_rest_endpoints_and_bounded_derivatives(self):
        start = np.array(HOME)
        plan = plan_start_alignment(start, {"start": start})
        self.assertEqual(plan["duration"], 0.)
        np.testing.assert_array_equal(sample_plan_derivatives(plan, 0.)[0], start)
        nearby = start.copy()
        nearby[0] += .00038
        brief = plan_start_alignment(start, {"start": nearby})
        self.assertGreater(brief["duration"], 0.)
        self.assertLess(brief["duration"], 1.)
        target = start + np.array([.034, .02, .02, -.03, .01, .01, .0009])
        for speed, ramp in ((.05, .1), (60, 1)):
            plan = plan_start_alignment(start, {"start": target, "speed": speed, "ramp": ramp})
            limits = motion_limits(min(speed, .6), min(ramp, .25))
            self.assertAlmostEqual(plan["duration"], edge_timing(target - start, limits, 0.)[0])
            for t, q in ((0, start), (plan["duration"], target)):
                state = sample_plan_derivatives(plan, t)
                np.testing.assert_allclose(state[0], q, atol=1e-14)
                np.testing.assert_allclose(state[1:], 0, atol=1e-14)
            for t in np.linspace(0, plan["duration"], 101):
                q, *derivatives = sample_plan_derivatives(plan, t)
                self.assertTrue(np.all(q >= np.minimum(start, target) - 1e-12))
                self.assertTrue(np.all(q <= np.maximum(start, target) + 1e-12))
                for derivative, limit in zip(derivatives, limits):
                    self.assertTrue(np.all(np.abs(derivative) <= limit + 1e-12))
        target[0] = start[0] + .036
        with self.assertRaisesRegex(ValueError, "Startup pose differs"):
            plan_start_alignment(start, {"start": target})
        target[0] = LOWER[0] - .001
        with self.assertRaises(ValueError):
            plan_start_alignment(start, {"start": target})

    def test_extrema_and_derivatives_independently(self):
        # Differentiate the polynomial coefficients, independent of the runtime formulas.
        p = np.polynomial.Polynomial([0, 0, 0, 0, 35, -84, 70, -20])
        u = np.linspace(0, 1, 10001)
        np.testing.assert_allclose(septic(u), p(u), atol=1e-13)
        for order, values in enumerate(derivatives(u), 1):
            np.testing.assert_allclose(values, p.deriv(order)(u), atol=2e-11)
            roots = p.deriv(order + 1).roots()
            critical = [0, 1] + [r.real for r in roots if abs(r.imag) < 1e-8 and 0 < r.real < 1]
            self.assertAlmostEqual(max(abs(p.deriv(order)(np.array(critical)))), PEAKS[order - 1], places=10)
        self.assertTrue(np.all(np.diff(septic(u)) >= 0))

    def test_random_edges_all_speeds_and_ramps_obey_continuous_limits(self):
        rng = np.random.default_rng(40)
        for speed in (0.05, 0.25, 0.5, 1, 1.5, 2, 3, 4, 5, 6, 8, 10, 15, 20, 60):
            for ramp in (0.1, 0.25, 0.5, 1):
                limits = motion_limits(speed, ramp)
                for _ in range(12):
                    delta = rng.uniform(-1, 1, 7) * (UPPER - LOWER)
                    duration, _, peaks = edge_timing(delta, limits)
                    for order, (values, limit) in enumerate(zip(derivatives(np.linspace(0, 1, 1001)), limits), 1):
                        actual = delta[:, None] * values / duration**order
                        self.assertTrue(np.all(np.abs(actual) <= limit[:, None] + 1e-11))
                        self.assertTrue(np.all(peaks[order - 1] <= limit + 1e-11))

    def test_stops_reversals_waits_and_gripper_are_jerk_continuous(self):
        target = list(HOME)
        target[0] += 0.5
        target[6] = 0.03
        plan = plan_sequence({"start": HOME, "speed": 3, "steps": [
            {"q": target}, {"kind": "wait", "seconds": 0.2}, {"q": HOME},
        ]}, ClearModel())
        for piece in plan["pieces"]:
            for t in (piece["start"], piece["end"]):
                for derivative in sample_plan_derivatives(plan, t)[1:]:
                    np.testing.assert_allclose(derivative, 0, atol=1e-12)
                for side in (-1, 1):
                    for derivative in sample_plan_derivatives(plan, t + side * 1e-8)[1:]:
                        np.testing.assert_allclose(derivative, 0, atol=2e-6)
        for frame in plan["frames"]:
            np.testing.assert_allclose(sample_plan_derivatives(plan, frame["t"])[0], frame["q"], atol=1e-14)
        for name in ("velocity", "acceleration", "jerk"):
            self.assertTrue(np.all(np.array(plan["peaks"][name]) <= plan["limits"][name]))

    def test_faster_moves_and_gentler_ramps_are_not_unbounded_time_scaling(self):
        delta = np.array([1.1, 0, 0, 0, 0, 0, 0])
        durations = [edge_timing(delta, motion_limits(s))[0] for s in (0.5, 1, 1.5, 2, 3)]
        self.assertTrue(all(b <= a for a, b in zip(durations, durations[1:])))
        self.assertLess(durations[-1], durations[1] * 0.5)
        self.assertGreater(edge_timing(delta, motion_limits(3, 0.25))[0], durations[-1])
        np.testing.assert_array_equal(motion_limits(3)[1], motion_limits(1)[1])
        np.testing.assert_array_equal(motion_limits(3)[2], motion_limits(1)[2])
        self.assertEqual(motion_limits(3)[0][6], 0.01)
        self.assertEqual(motion_limits(10)[0][0], 2.5)
        self.assertEqual(motion_limits(20)[0][0], 5.0)
        np.testing.assert_array_equal(motion_limits(20)[1], motion_limits(10)[1] * 4)
        np.testing.assert_array_equal(motion_limits(20)[2], motion_limits(10)[2] * 8)
        self.assertEqual(motion_limits(20)[0][6], 0.02)
        for bad in (0, 60.01, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                motion_limits(bad)
        for bad in (0, 1.01, float("nan")):
            with self.assertRaises(ValueError):
                motion_limits(1, bad)

    def test_new_maximum_triples_speed_but_preserves_waits(self):
        for ramp in (1, .5, .25):
            target = list(HOME)
            target[0] += .5
            target[6] = .04
            tiny = target.copy()
            tiny[0] += 1e-7
            steps = [{"kind": "move", "q": target},
                     {"kind": "gripper", "opening": .01},
                     {"kind": "wait", "seconds": 2},
                     {"kind": "move", "q": tiny}]
            old, new = [plan_sequence({"start": HOME, "speed": speed,
                        "ramp": ramp, "steps": steps}, ClearModel()) for speed in (20, 60)]
            self.assertEqual(len(old['pieces']), len(new['pieces']))
            for before, after in zip(old['pieces'], new['pieces']):
                stationary = before['q0'] == before['q1']
                factor = 1 if stationary else 1 / 3
                self.assertAlmostEqual(after['end'] - after['start'],
                                       (before['end'] - before['start']) * factor)
                np.testing.assert_array_equal(before['q0'], after['q0'])
                np.testing.assert_array_equal(before['q1'], after['q1'])
            self.assertAlmostEqual(new['duration'] - 2, (old['duration'] - 2) / 3)

    def test_step_speed_isolates_arm_timing_preserves_wait_and_fingers(self):
        from copy import deepcopy
        target = list(HOME)
        target[0] += .4
        target[6] = .04
        payload = {"start": HOME, "speed": 57.25, "ramp": .25, "steps": [
            {"kind": "move", "q": target}, {"kind": "wait", "seconds": 2},
            {"kind": "gripper", "opening": .01}, {"kind": "move", "q": HOME}]}
        baseline = plan_sequence(payload, ClearModel())
        explicit = deepcopy(payload)
        explicit["steps"][0]["speed"] = payload["speed"]
        legacy = plan_sequence(explicit, ClearModel())
        self.assertEqual(baseline["pieces"], legacy["pieces"])
        explicit["steps"][0]["speed"] /= 2
        slower = plan_sequence(explicit, ClearModel())
        for i, (a, b) in enumerate(zip(baseline["pieces"], slower["pieces"])):
            factor = 2 if i == 0 else 1
            self.assertAlmostEqual(b["end"]-b["start"], factor*(a["end"]-a["start"]))
            self.assertEqual(a["q0"], b["q0"])
            self.assertEqual(a["q1"], b["q1"])
            for u in np.linspace(0.01, .99, 31):
                aa = sample_plan_derivatives(baseline, a["start"]+u*(a["end"]-a["start"]))
                bb = sample_plan_derivatives(slower, b["start"]+u*(b["end"]-b["start"]))
                for order in range(4):
                    np.testing.assert_allclose(bb[order], aa[order]/factor**order, atol=1e-10)
        for invalid in (0, 60.01, None, float("nan"), True, "20"):
            explicit["steps"][0]["speed"] = invalid
            with self.assertRaises(ValueError):
                plan_sequence(explicit, ClearModel())
        for kind in ("wait", "gripper"):
            with self.assertRaisesRegex(ValueError, "arm movements"):
                plan_sequence({**payload, "steps": [{"kind": kind, "speed": 20}]}, ClearModel())

    def test_trace_retains_maximum_run_and_settling_at_both_rates(self):
        # Worst allowed start delta at the lowest speed/ramp bounds startup.
        target = np.array(HOME) + np.array([.034999]*6+[.000999])
        target[6] = HOME[6]+.000999
        alignment = plan_start_alignment(HOME, {"start": target.tolist(), "speed": .05, "ramp": .1})
        self.assertLess(alignment["duration"], 15)
        for hz in (50, 100):
            trace = MotionTrace({"duration": 300}, hz)
            trace.metadata["startup_alignment"] = alignment
            end = 300 + alignment["duration"] + 5
            for tick in range(int(end*hz)+1):
                trace.append({"wall_time": tick/hz, "phase": "settling"})
            snap = trace.snapshot()
            self.assertEqual(snap["summary"]["dropped_samples"], 0)
            self.assertEqual(snap["samples"][0]["wall_time"], 0)
            self.assertGreaterEqual(snap["samples"][-1]["wall_time"], end-1/hz)

    def test_trace_retains_repeated_dock_waits_and_final_settling(self):
        for hz in (50, 100):
            trace = MotionTrace({'duration': 8., 'tool_changes': [{} for _ in range(8)]}, hz)
            trace.metadata['startup_alignment'] = {'duration': 1.}
            trace.metadata['dock_waits'] = [{'wait_seconds': 5.} for _ in range(8)]
            end = 1 + 8 + 40 + 5
            for tick in range(end * hz + 1):
                trace.append({'wall_time': tick / hz, 'phase': 'settling'})
            trace.append({'wall_time': end + 1., 'phase': 'settling'})
            snap = trace.snapshot()
            self.assertEqual(snap['summary']['dropped_samples'], 0)
            self.assertEqual(snap['samples'][0]['wall_time'], 0.)
            self.assertEqual(snap['samples'][-1]['wall_time'], end)

    def test_zero_length_and_tiny_moves_have_exact_endpoints(self):
        for distance in (0, 1e-12, 1e-5):
            target = list(HOME)
            target[0] += distance
            plan = plan_sequence({"start": HOME, "speed": 10, "steps": [{"q": target}]}, ClearModel())
            self.assertGreaterEqual(plan["duration"], 0.25)
            np.testing.assert_array_equal(sample_plan_derivatives(plan, plan["duration"])[0], target)

    def test_python_and_browser_sample_the_same_generated_plan(self):
        target = list(HOME)
        target[0] = -0.7
        target[6] = 0.04
        plan = plan_sequence({"start": HOME, "speed": 3, "steps": [
            {"q": target, "speed": 1.5}, {"kind": "wait", "seconds": 0.3}, {"q": HOME},
        ]}, ClearModel())
        times = list(np.linspace(-1, plan["duration"] + 1, 101))
        code = "import {sample} from './web/src/document.js'; let s=''; for await (const c of process.stdin) s+=c; const {plan,times}=JSON.parse(s); console.log(JSON.stringify(times.map(t=>sample(plan,t))));"
        result = subprocess.run(["node", "--input-type=module", "-e", code], cwd=ROOT,
                                input=json.dumps({"plan": plan, "times": times}), text=True,
                                capture_output=True, check=True)
        np.testing.assert_allclose(json.loads(result.stdout),
                                   [sample_plan_derivatives(plan, t)[0] for t in times], atol=1e-14)

    def test_trace_is_bounded_and_retains_motion_after_long_hold(self):
        trace = MotionTrace({"duration": 1}, 50, capacity=2)
        for t in (0, 0.5, 1, 100):
            trace.append({"wall_time": t, "phase": "ramp"})
        result = trace.snapshot()
        self.assertEqual([r["wall_time"] for r in result["samples"]], [0.5, 1])
        self.assertEqual(result["summary"]["dropped_samples"], 1)

    def test_trace_reports_known_tracking_and_timing_errors(self):
        trace = MotionTrace({"duration": 2}, 50)
        for i, error in enumerate((0.01, -0.03)):
            trace.append({"wall_time": 1 + i * 0.02, "phase": "motion",
                          "tracking_error": [error] * 7, "command_interval": 0.02 + 0.02 * i,
                          "skipped_ticks": i, "feedback_age": [0.01] * 7})
        summary = trace.snapshot()["summary"]
        np.testing.assert_allclose(summary["rms_tracking_error"], np.sqrt(0.0005))
        np.testing.assert_allclose(summary["max_tracking_error"], 0.03)
        self.assertEqual(summary["skipped_ticks"], 1)
        self.assertEqual(summary["max_command_interval_ms"], 40)
        self.assertEqual(summary["max_feedback_age_ms"], 10)

    def test_legacy_quintic_plans_still_have_matching_analytic_commands(self):
        target = np.array(HOME)
        target[0] += 0.4
        plan = {"interpolation": "quintic", "duration": 2, "pieces": [
            {"start": 0, "end": 2, "q0": HOME, "q1": target.tolist()}]}
        q, v, a, j = sample_plan_derivatives(plan, 0.5)
        self.assertAlmostEqual(q[0], 0.4 * 0.103515625)
        h = 1e-5
        before = sample_plan_derivatives(plan, 0.5 - h)
        after = sample_plan_derivatives(plan, 0.5 + h)
        for order, actual in enumerate((v, a, j)):
            np.testing.assert_allclose(actual, (after[order] - before[order]) / (2 * h), atol=1e-8)


if __name__ == "__main__":
    unittest.main()
