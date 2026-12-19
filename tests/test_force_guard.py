"""Force guard building blocks: pure numpy rules, recorded-pass baselines, TCP Jacobian.

No hardware, no server. Only the Jacobian tests build RobotModel geometry.
"""
import json
import math
import subprocess
import sys
import time
import tracemalloc
import unittest

import numpy as np

from rebot_planner import force_guard as fg
from rebot_planner.force_guard import (ForceGuard, PassRecorder, settings_for, validate_baseline, lookup,
                                       RATED_NM, MODEL_FLOORS_NM, RECORDED_FLOORS_NM)
from rebot_planner.model import ROOT

DT = 1 / 64  # Exact in binary, so grace boundaries never land on a rounding tie.
ZERO = np.zeros(6)
# Force map whose output is 20x the filtered J1-J3 residual (synthetic, 1/m).
P20 = np.hstack([20 * np.eye(3), np.zeros((3, 3))])


def key(**changes):
    base = {'q0': [0., .8, .9, 0., .1, -1., 0.], 'q1': [.2, .9, 1., .1, .1, -1., 0.],
            'mode': 'joint', 'speed': .3, 'tool_identity': 'wingman:none',
            'gravity_sha': 'abc123', 'hardware_sha': 'def456', 'direction': 'forward'}
    base.update(changes)
    return base


def vec(**joints):
    out = np.zeros(6)
    for name, value in joints.items():
        out[int(name[1]) - 1] = value
    return out


class Run:
    """Drive a guard at a fixed tick with tau = baseline + d.

    grace_over starts the move 1 s earlier, so the first tick is already outside
    the start grace and seeds the EWMA with its own residual.
    """

    def __init__(self, guard, settings, p_map=P20, start=0., grace_over=False):
        self.guard, self.settings, self.p_map, self.now = guard, settings, p_map, start
        guard.start(start - 1. if grace_over else start, 'item-1')

    def tick(self, d=ZERO, v=None, tau=None, baseline=None, p_map='default'):
        baseline = np.full(6, .5) if baseline is None else baseline
        tau = baseline + d if tau is None else tau
        result = self.guard.update(self.now, None if tau is False else tau, baseline,
                                   self.p_map if p_map == 'default' else p_map,
                                   np.full(6, .1) if v is None else v, self.settings)
        self.now += DT
        return result

    def ewma_to(self, target, e_now):
        """Tick with the residual that moves the J1 EWMA from e_now to target."""
        return self.tick(vec(j1=(target - (1 - fg.EWMA_ALPHA) * e_now) / fg.EWMA_ALPHA))


class SettingsTests(unittest.TestCase):
    def test_rated_matches_force_move_limits(self):
        from rebot_planner import planning
        limits = getattr(planning, 'FORCE_MOVE_JOINT_LIMIT_NM', None)
        if limits is None:
            self.skipTest('planning has no FORCE_MOVE_JOINT_LIMIT_NM')
        np.testing.assert_array_equal(RATED_NM, np.asarray(limits)[:6])

    def test_module_imports_without_planning_model_or_tesseract(self):
        code = ('import sys, rebot_planner.force_guard; '
                'bad = [m for m in ("rebot_planner.planning", "rebot_planner.model", "rebot_planner.hardware", '
                '"tesseract_robotics", "scipy") if m in sys.modules]; print(bad)')
        out = subprocess.run([sys.executable, '-c', code], cwd=ROOT, capture_output=True, text=True, check=True)
        self.assertEqual(out.stdout.strip(), '[]')

    def test_floors_scale_up_only_above_reference_force(self):
        model = settings_for(15, False)
        self.assertEqual((model.force_n, model.baseline), (15., 'model'))
        np.testing.assert_allclose(model.floors_nm, [1.5, 3.0, 2.5, 1.2, .8, .8])
        np.testing.assert_allclose(settings_for(5, False).floors_nm, MODEL_FLOORS_NM)
        np.testing.assert_allclose(settings_for(30, False).floors_nm, 2 * MODEL_FLOORS_NM)
        recorded = settings_for(8, True)
        self.assertEqual(recorded.baseline, 'recorded')
        np.testing.assert_allclose(recorded.floors_nm, [.6, 1., 1., .35, .3, .3])
        np.testing.assert_allclose(settings_for(3, True).floors_nm, RECORDED_FLOORS_NM)
        np.testing.assert_allclose(settings_for(20, True).floors_nm, 2.5 * RECORDED_FLOORS_NM)
        np.testing.assert_allclose(settings_for(100, False).floors_nm, MODEL_FLOORS_NM * 100 / 15)
        with self.assertRaises(ValueError):
            settings_for(30, False).floors_nm[0] = 0.  # Shared settings are read-only.

    def test_contact_threshold_is_operator_selected(self):
        for value in (1, 110):
            self.assertEqual(settings_for(value, False).force_n, value)
        for value in (5e-324, 1e308):
            guard = ForceGuard()
            guard.start(0, 'test')
            guard.update(0, vec(j1=1.), np.zeros(6), P20, None, settings_for(value, False))
            json.dumps(guard.readout(), allow_nan=False)
        for bad in (True, 0, float('nan'), float('inf'), -5, 10**400):
            with self.subTest(force=bad), self.assertRaisesRegex(ValueError, 'positive and finite'):
                settings_for(bad, False)


class ForceGuardTests(unittest.TestCase):
    def setUp(self):
        self.guard = ForceGuard()
        self.model = settings_for(15, False)

    def run_past_grace(self, settings=None, p_map=P20):
        return Run(self.guard, settings or self.model, p_map, grace_over=True)

    def test_quiet_move_never_trips_and_reads_out_force_ratio(self):
        run = self.run_past_grace()
        for _ in range(100):
            self.assertIsNone(run.tick(vec(j1=.3, j2=-.2, j3=.1)))
        readout = self.guard.readout()
        self.assertAlmostEqual(readout['force_n'], 20 * math.sqrt(.14), places=9)
        self.assertEqual((readout['threshold_n'], readout['baseline'], readout['note']), (15., 'model', None))
        # Largest of the force (7.48 N / 15 N), floor and rated ratios.
        self.assertAlmostEqual(readout['ratio'], 20 * math.sqrt(.14) / 15, places=9)

    def test_tcp_force_trips_on_third_consecutive_tick(self):
        run = self.run_past_grace()
        d = vec(j1=1.0)  # 20 N > 15 N; J1 1.0 < 1.5 N·m floor.
        self.assertIsNone(run.tick(d))
        self.assertIsNone(run.tick(d))
        trip = run.tick(d)
        self.assertIsNotNone(trip)
        self.assertEqual(set(trip), {'reason', 'force_n', 'force_vec_n', 'joint_nm', 'threshold_n', 'baseline'})
        self.assertIn('TCP force', trip['reason'])
        self.assertEqual((trip['threshold_n'], trip['baseline']), (15., 'model'))
        np.testing.assert_allclose(trip['force_vec_n'], [20., 0, 0])
        self.assertAlmostEqual(trip['force_n'], 20.)
        np.testing.assert_allclose(trip['joint_nm'], d)
        json.dumps(trip)
        # Latched until the next start.
        self.assertIsNone(run.tick(d))
        self.assertEqual(self.guard.tripped['reason'], trip['reason'])
        self.guard.start(run.now, 'next')
        self.assertIsNone(self.guard.tripped)

    def test_interrupted_streak_does_not_trip(self):
        run = self.run_past_grace()
        self.assertIsNone(run.tick())
        e = 0.
        # Filtered J1 1.0 is 20 N (violating), 0.5 is 10 N; floors are not reached.
        for target in (1., 1., .5, 1., 1., .5, 1., 1.):
            self.assertIsNone(run.ewma_to(target, e))
            e = target
            self.assertAlmostEqual(self.guard.readout()['force_n'], 20 * target)
        self.assertIsNotNone(run.ewma_to(1., e))

    def test_ewma_alpha_and_seeding(self):
        run = Run(self.guard, self.model)
        run.tick(ZERO)
        run.tick(vec(j1=.5))
        self.assertAlmostEqual(self.guard.readout()['force_n'], 20 * .3 * .5)
        run.tick(vec(j1=.5))
        self.assertAlmostEqual(self.guard.readout()['force_n'], 20 * (.3 * .5 + .7 * .15))
        # A new move seeds with its first residual (no carry-over).
        self.guard.start(run.now, 'b')
        run.tick(vec(j1=.5))
        self.assertAlmostEqual(self.guard.readout()['force_n'], 10.)

    def test_single_spike_is_filtered(self):
        run = self.run_past_grace()
        self.assertIsNone(run.tick(ZERO))
        self.assertIsNone(run.tick(vec(j1=2.4)))  # Filtered to 0.72 -> 14.4 N.
        for _ in range(10):
            self.assertIsNone(run.tick(ZERO))

    def test_joint_floor_catches_link_contact_without_force_map(self):
        run = self.run_past_grace(p_map=None)
        for _ in range(20):
            self.assertIsNone(run.tick(vec(j2=2.9, j1=1.4)))  # Below floors 3.0/1.5.
        self.assertEqual(self.guard.readout()['note'], 'no force map: joint floors only')
        self.assertIsNone(self.guard.readout()['force_n'])
        d = vec(j2=3.5)  # Filtered: 3.08, 3.21, 3.29.
        self.assertIsNone(run.tick(d))
        self.assertIsNone(run.tick(d))
        trip = run.tick(d)
        self.assertIn('J2 external torque', trip['reason'])
        self.assertIsNone(trip['force_n'])
        self.assertIsNone(trip['force_vec_n'])

    def test_joint_floor_trips_when_force_map_sees_little(self):
        run = self.run_past_grace(p_map=np.zeros((3, 6)))
        for _ in range(2):
            self.assertIsNone(run.tick(vec(j5=.9)))
        trip = run.tick(vec(j5=.9))
        self.assertIn('J5 external torque', trip['reason'])
        self.assertEqual(trip['force_n'], 0.)

    def test_recorded_floors_are_tighter(self):
        recorded = settings_for(8, True)
        d = vec(j4=.5)  # Above recorded 0.35, below model 1.2.
        run = self.run_past_grace(recorded, np.zeros((3, 6)))
        trips = [run.tick(d) for _ in range(3)]
        self.assertIn('J4 external torque', trips[-1]['reason'])
        self.assertEqual(trips[-1]['baseline'], 'recorded')
        run = self.run_past_grace(self.model, np.zeros((3, 6)))
        self.assertTrue(all(run.tick(d) is None for _ in range(20)))

    def test_recorded_force_threshold(self):
        run = self.run_past_grace(settings_for(8, True))
        d = vec(j3=.45)  # 9 N > 8 N; J3 0.45 < 1.0 floor.
        trips = [run.tick(d) for _ in range(3)]
        self.assertEqual(trips[:2], [None, None])
        self.assertIn('TCP force 9.0 N exceeds 8 N (recorded baseline)', trips[2]['reason'])

    def test_rated_ceiling_uses_raw_torque_and_is_never_relaxed(self):
        run = Run(self.guard, self.model)
        tau = vec(j4=5.2)
        # Baseline equal to tau: no residual at all, still over rated, inside start grace.
        trips = [run.tick(tau=tau, baseline=tau) for _ in range(3)]
        self.assertEqual(trips[:2], [None, None])
        self.assertIn('J4 torque 5.20 N·m exceeds rated 5', trips[2]['reason'])
        self.assertLess(run.now, fg.GRACE_S)
        run = Run(self.guard, self.model)
        self.assertTrue(all(run.tick(tau=vec(j1=-10.9), baseline=vec(j1=-10.9)) is None for _ in range(10)))

    def test_start_grace_doubles_force_and_floor_thresholds_for_0_3_s(self):
        run = Run(self.guard, self.model)
        d = vec(j1=1.0)  # 20 N < 30 N doubled threshold; J1 1.0 < 1.5 floor.
        while run.now < fg.GRACE_S - 1e-9:
            self.assertIsNone(run.tick(d))
            self.assertEqual(self.guard.readout()['threshold_n'], 30.)
        trips = [run.tick(d) for _ in range(3)]
        self.assertEqual(trips[:2], [None, None])
        self.assertEqual(trips[2]['threshold_n'], 15.)
        self.assertIn('TCP force 20.0 N exceeds 15 N', trips[2]['reason'])
        guard = ForceGuard()
        run = Run(guard, self.model, p_map=None)
        while run.now < fg.GRACE_S:
            self.assertIsNone(run.tick(vec(j2=4.0)))
        trips = [run.tick(vec(j2=4.0)) for _ in range(3)]
        self.assertIn('J2 external torque 4.00 N·m exceeds 3.00 N·m', trips[2]['reason'])

    def test_start_without_grace_uses_single_thresholds_from_the_first_tick(self):
        self.guard.start(0., 'nudge', grace=False)
        now, d = 0., vec(j1=1.0)  # 20 N: over 15 N at once, hidden only by start grace.
        trips = []
        for _ in range(3):
            trips.append(self.guard.update(now, np.full(6, .5) + d, np.full(6, .5), P20, np.full(6, .1), self.model))
            self.assertEqual(self.guard.readout()['threshold_n'], 15.)
            now += DT
        self.assertEqual(trips[:2], [None, None])
        self.assertIn('TCP force 20.0 N exceeds 15 N', trips[2]['reason'])
        # Velocity-reversal grace still applies without start grace.
        self.guard.start(0., 'nudge', grace=False)
        v_pos, v_neg = np.full(6, .1), vec(j1=-.1, j2=.1, j3=.1, j4=.1, j5=.1, j6=.1)
        now = 0.
        for v in (v_pos, v_neg):
            self.assertIsNone(self.guard.update(now, np.full(6, .5), np.full(6, .5), P20, v, self.model))
            now += DT
        self.assertIsNone(self.guard.update(now, np.full(6, .5) + d, np.full(6, .5), P20, v_neg, self.model))
        self.assertEqual(self.guard.readout()['threshold_n'], 30.)

    def test_grace_does_not_hide_double_threshold(self):
        run = Run(self.guard, self.model)
        d = vec(j1=1.6)  # 32 N > 30 N even in grace.
        trips = [run.tick(d) for _ in range(3)]
        self.assertIn('TCP force 32.0 N exceeds 30 N', trips[2]['reason'])

    def test_velocity_reversal_restarts_grace(self):
        run = self.run_past_grace()
        v_pos, v_neg = np.full(6, .1), vec(j1=-.1, j2=.1, j3=.1, j4=.1, j5=.1, j6=.1)
        for _ in range(10):
            self.assertIsNone(run.tick(v=v_pos))
        reversal = run.now
        self.assertIsNone(run.tick(v=v_neg))
        d = vec(j1=1.0)  # 20 N: hidden only by the renewed grace.
        while run.now < reversal + fg.GRACE_S - 1e-9:
            self.assertIsNone(run.tick(d, v=v_neg))
        trips = [run.tick(d, v=v_neg) for _ in range(3)]
        self.assertIsNotNone(trips[2])

    def test_reversal_through_rest_counts_but_deadband_noise_does_not(self):
        run = self.run_past_grace()
        d = vec(j1=1.0)
        # +0.1 -> 0 -> 0 -> -0.1 is a reversal (last moving sign is remembered).
        for v in (.1, 0., 0., -.1):
            self.assertIsNone(run.tick(v=vec(j6=v)))
        self.assertTrue(all(run.tick(d, v=vec(j6=-.1)) is None for _ in range(10)))
        # Sub-deadband sign flicker is not a reversal: trips on the third tick.
        run = self.run_past_grace()
        trips = [run.tick(d, v=vec(j6=v)) for v in (.1, .0005, -.0009)]
        self.assertEqual(trips[:2], [None, None])
        self.assertIsNotNone(trips[2])
        # Just beyond the deadband is a reversal.
        run = self.run_past_grace()
        self.assertIsNone(run.tick(d, v=vec(j6=.1)))
        self.assertTrue(all(run.tick(d, v=vec(j6=-.0011)) is None for _ in range(10)))
        # None velocity is treated as zero (no reversal).
        run = self.run_past_grace()
        self.assertIsNone(self.guard.update(run.now, d + .5, np.full(6, .5), P20, None, self.model))
        self.assertIsNone(self.guard.update(run.now + DT, d + .5, np.full(6, .5), P20, None, self.model))
        self.assertIsNotNone(self.guard.update(run.now + 2 * DT, d + .5, np.full(6, .5), P20, None, self.model))

    def test_missing_torque_trips_after_three_consecutive_ticks(self):
        run = self.run_past_grace()
        self.assertIsNone(run.tick(tau=False))
        self.assertEqual(self.guard.readout()['note'], 'torque feedback missing')
        self.assertIsNone(run.tick(tau=np.array([0, 0, np.nan, 0, 0, 0.])))
        self.assertIsNone(run.tick())  # A valid tick clears the missing count.
        self.assertIsNone(run.tick(tau=False))
        self.assertIsNone(run.tick(tau=False))
        trip = run.tick(tau=False)
        self.assertEqual(trip['reason'], 'torque feedback missing')
        self.assertIsNone(trip['force_n'])
        self.assertEqual(len(trip['joint_nm']), 6)
        json.dumps(trip)

    def test_missing_torque_before_any_sample_and_bad_baseline(self):
        run = Run(self.guard, self.model)
        trips = [run.tick(tau=False) for _ in range(3)]
        self.assertIsNone(trips[2]['joint_nm'])
        run = Run(self.guard, self.model)
        bad = np.full(6, .5); bad[1] = np.nan
        trips = [run.tick(tau=np.zeros(6), baseline=bad) for _ in range(3)]
        self.assertEqual(trips[2]['reason'], 'force baseline missing')

    def test_missing_tick_neither_counts_nor_breaks_a_violation_streak(self):
        run = self.run_past_grace()
        d = vec(j1=1.0)
        self.assertIsNone(run.tick(d))
        self.assertIsNone(run.tick(d))
        self.assertIsNone(run.tick(tau=False))
        self.assertIsNotNone(run.tick(d))

    def test_inactive_guard_and_readout_before_start(self):
        self.assertEqual(self.guard.readout(),
                         {'force_n': None, 'threshold_n': None, 'ratio': None, 'baseline': None, 'note': None})
        self.assertIsNone(self.guard.update(0., np.full(6, 50.), ZERO, P20, None, self.model))
        self.guard.start(0., 'a')
        self.guard.reset()
        self.assertIsNone(self.guard.update(1., np.full(6, 50.), ZERO, P20, None, self.model))

    def test_bad_force_map_falls_back_to_joint_floors(self):
        for p_map in (np.full((3, 6), np.nan), np.zeros((2, 6)), P20.tolist()):
            with self.subTest(p_map=type(p_map)):
                guard = ForceGuard()
                guard.start(0., 'x')
                guard.update(0., np.full(6, .6), np.full(6, .5), p_map, None, self.model)
                if isinstance(p_map, list):
                    self.assertAlmostEqual(guard.readout()['force_n'], 20 * math.sqrt(.03))
                else:
                    self.assertEqual(guard.readout()['note'], 'no force map: joint floors only')

    def test_rated_trip_for_hold_and_guide(self):
        guard = ForceGuard()
        over = vec(j2=11.5)
        self.assertIsNone(guard.rated_trip(over))
        self.assertIsNone(guard.rated_trip(over))
        self.assertIsNone(guard.rated_trip(vec(j2=10.)))  # Streak broken.
        self.assertIsNone(guard.rated_trip(None))
        self.assertIsNone(guard.rated_trip(over))
        self.assertIsNone(guard.rated_trip(np.full(6, np.nan)))  # Missing: unchanged.
        self.assertIsNone(guard.rated_trip(over))
        trip = guard.rated_trip(-over)
        self.assertIn('J2 torque 11.50 N·m exceeds rated 11', trip['reason'])
        np.testing.assert_allclose(trip['joint_nm'], -over)
        self.assertFalse(guard.active)  # Works without start().

    def test_rated_streak_does_not_carry_from_a_trip_into_the_hold(self):
        # A hard impact: the moving guard trips (with back-off) while J2 is over
        # rated on the last two ticks. The CAN thread calls rated_trip on every
        # tick, then resets the guard when the trip freezes the stream. The hold
        # that follows must need its own three over-rated ticks, so the moving trip
        # (and its back-off) is not replaced by an immediate "rated torque
        # exceeded at rest" trip from stale feedback.
        run = self.run_past_grace()
        contact = vec(j1=1.0)  # 20 N > 15 N.
        over = np.full(6, .5) + vec(j1=1.0, j2=11.5)
        trips = []
        for tau in (np.full(6, .5) + contact, over, over):
            trips.append(run.tick(tau=tau))
            self.assertIsNone(self.guard.rated_trip(tau))
        self.assertEqual(trips[:2], [None, None])
        self.assertIsNotNone(trips[2])  # The moving trip.
        self.guard.reset()  # _LiveControl._finish on the freeze.
        self.assertIsNone(self.guard.rated_trip(over))
        self.assertIsNone(self.guard.rated_trip(over))
        self.assertIn('J2 torque 12.00 N·m exceeds rated', self.guard.rated_trip(over)['reason'])
        # start() (a new move) clears the streak as well.
        self.guard.rated_trip(over)
        self.guard.start(run.now, 'next')
        self.assertIsNone(self.guard.rated_trip(over))
        self.assertIsNone(self.guard.rated_trip(over))
        self.assertIsNotNone(self.guard.rated_trip(over))

    def test_model_ceiling_stops_a_recorded_pass_from_absorbing_contact(self):
        # Pass 1 (model baseline, 15 N) brushes a fixture at 0.9x the largest
        # tolerated contact: no trip, and the pass is accepted as a baseline.
        model_settings = settings_for(15, False)
        brush = vec(j1=.675)  # 13.5 N through P20; J1 below the 1.5 N·m floor.
        n = 400
        guard = ForceGuard()
        guard.start(-1., 'pass-1')
        recorder = PassRecorder()
        model = np.full(6, .5)
        for i in range(n):
            tau = model + brush
            self.assertIsNone(guard.update(i * DT, tau, model, P20, np.full(6, .1), model_settings))
            recorder.add(i / (n - 1), tau - model)
        residual = validate_baseline(json.loads(json.dumps(recorder.finalize(key()))), key())
        np.testing.assert_allclose(residual[:, 0], .675)

        def second_pass(force_n, contact, ceiling):
            settings = settings_for(force_n, True)
            guard.start(-1., 'pass-2')
            for i in range(n):
                s = i / (n - 1)
                baseline = model + lookup(residual, s)
                trip = guard.update(i * DT, model + contact, baseline, P20, np.full(6, .1), settings,
                                    ceiling=(model, model_settings) if ceiling else None)
                if trip is not None:
                    return trip
            return None

        harder = vec(j1=.8)  # 16 N: the model baseline alone trips on this.
        for force_n in (15, 8):
            with self.subTest(force_n=force_n):
                # Without the ceiling the absorbed 13.5 N hides the extra contact.
                self.assertIsNone(second_pass(force_n, harder, ceiling=False))
                trip = second_pass(force_n, harder, ceiling=True)
                self.assertIn('TCP force 16.0 N exceeds 15 N (model ceiling)', trip['reason'])
                self.assertEqual((trip['threshold_n'], trip['baseline']), (15., 'recorded'))
                np.testing.assert_allclose(trip['force_vec_n'], [16., 0, 0])
                np.testing.assert_allclose(trip['joint_nm'], harder)
                # The recorded brush itself still passes under the ceiling.
                self.assertIsNone(second_pass(force_n, brush, ceiling=True))

    def test_model_ceiling_floors_bound_an_edited_baseline(self):
        # An edited/imported residual at the model floor on J2 (inside the
        # per-joint box): extra J2 torque past the model floor trips the ceiling.
        model_settings = settings_for(15, False)
        recorded = settings_for(15, True)  # recorded floors x 15/8: J2 1.875 N·m.
        model = np.full(6, .5)
        run = self.run_past_grace(recorded, np.zeros((3, 6)))
        residual = vec(j2=-3.)
        tau = model + vec(j2=-4.5)  # 1.5 N·m past the edited residual.
        trips = [self.guard.update(run.now + i * DT, tau, model + residual, np.zeros((3, 6)), None,
                                   recorded, ceiling=(model, model_settings)) for i in range(3)]
        self.assertEqual(trips[:2], [None, None])
        self.assertIn('J2 external torque 4.50 N·m exceeds 3.00 N·m (model ceiling)', trips[2]['reason'])

    def test_clean_recorded_baseline_keeps_its_sensitivity_under_the_ceiling(self):
        # Realistic free-air model error (J2 2 N·m, below the 3 N·m floor) recorded
        # as the baseline: at 8 N neither channel trips on that residual alone, and
        # an 8.5 N contact still trips on the recorded threshold.
        p5 = np.hstack([5 * np.eye(3), np.zeros((3, 3))])
        model_settings = settings_for(15, False)
        recorded = settings_for(8, True)
        model = np.full(6, .5)
        residual = np.array([.3, -2., .8, .3, .1, 0.])
        run = self.run_past_grace(recorded, p5)

        def ticks(contact, count):
            out = []
            for i in range(count):
                out.append(self.guard.update(run.now, model + residual + contact, model + residual, p5,
                                             np.full(6, .1), recorded, ceiling=(model, model_settings)))
                run.now += DT
            return out

        self.assertTrue(all(t is None for t in ticks(ZERO, 100)))
        self.assertLess(self.guard.readout()['ratio'], .8)  # Ceiling: 10.9 N / 15 N.
        # 8.5 N contact; model ceiling stays below 15 N and its floors (13.2 N).
        trips = [t for t in ticks(vec(j1=-1.7), 10) if t is not None]
        self.assertEqual(len(trips), 1)
        self.assertIn('(recorded baseline)', trips[0]['reason'])

    def test_ceiling_with_non_finite_model_baseline_counts_as_missing(self):
        run = self.run_past_grace(settings_for(8, True))
        bad = np.full(6, np.nan)
        trips = [self.guard.update(run.now + i * DT, np.full(6, .5), np.full(6, .5), P20, None,
                                   settings_for(8, True), ceiling=(bad, self.model)) for i in range(3)]
        self.assertEqual(trips[2]['reason'], 'force baseline missing')

    def test_update_and_lookup_are_cheap(self):
        guard = ForceGuard()
        settings = settings_for(15, False)
        residual = np.random.default_rng(3).normal(0, .1, (64, 6))
        rest = np.zeros(6)
        tau = np.array([.1, 4., -2., .3, .05, 0.])
        base = tau - .01
        v = np.full(6, .2)
        guard.start(0., 'timing')
        n = 3000
        start = time.perf_counter()
        for i in range(n):
            lookup(residual, i / n, out=rest)
            guard.update(i * DT, tau, base, P20, v, settings)
        average = (time.perf_counter() - start) / n
        self.assertIsNone(guard.tripped)
        self.assertLess(average, 300e-6, f'{average * 1e6:.1f} us per tick')
        # Recorded baseline with the model ceiling: a second filter, same budget.
        guard.start(0., 'timing-ceiling')
        recorded, ceiling = settings_for(8, True), (base, settings)
        start = time.perf_counter()
        for i in range(n):
            lookup(residual, i / n, out=rest)
            guard.update(i * DT, tau, base, P20, v, recorded, ceiling=ceiling)
        average = (time.perf_counter() - start) / n
        self.assertIsNone(guard.tripped)
        self.assertLess(average, 300e-6, f'{average * 1e6:.1f} us per tick')


class PassRecorderTests(unittest.TestCase):
    @staticmethod
    def fill(recorder, s_values, function):
        for s in s_values:
            recorder.add(float(s), function(s))

    def test_bins_median_and_spread(self):
        recorder = PassRecorder()
        s = (np.arange(1280) + .5) / 1280  # 20 samples per bin.
        noise = np.where(np.arange(len(s)) % 2, .1, -.1)
        for value, sign in zip(s, noise):
            recorder.add(float(value), np.array([.5 * value, -.3, .2, 0, 0, .1]) + sign)
        baseline = recorder.finalize(key())
        self.assertEqual(recorder.reason, '')
        self.assertEqual((baseline['version'], baseline['bins']), (1, 64))
        self.assertTrue(baseline['source'].startswith('recorded pass 20'))
        self.assertEqual(baseline['key'], key())
        residual = np.asarray(baseline['residual_nm'])
        spread = np.asarray(baseline['spread_nm'])
        self.assertEqual(residual.shape, (64, 6))
        centers = (np.arange(64) + .5) / 64
        np.testing.assert_allclose(residual[:, 0], .5 * centers, atol=.02)
        np.testing.assert_allclose(residual[:, 1], -.3, atol=.02)
        np.testing.assert_allclose(spread, .1, atol=.03)
        # JSON round trip validates as the same move.
        restored = json.loads(json.dumps(baseline))
        np.testing.assert_allclose(validate_baseline(restored, key()), residual)

    def test_empty_bins_are_interpolated_between_centers(self):
        recorder = PassRecorder()
        centers = (np.arange(64) + .5) / 64
        filled = [k for k in range(64) if not 10 <= k < 16]  # 58/64 = 91% coverage.
        for k in filled:
            recorder.add(float(centers[k]), np.full(6, .2) + np.array([1, -1, .5, 0, 0, 0]) * .4 * centers[k])
        residual = np.asarray(recorder.finalize(key())['residual_nm'])
        expected = np.full((64, 6), .2) + np.outer(centers, [1, -1, .5, 0, 0, 0]) * .4
        np.testing.assert_allclose(residual, expected, atol=1e-12)

    def test_edges_hold_the_nearest_filled_bin(self):
        recorder = PassRecorder()
        centers = (np.arange(64) + .5) / 64
        for k in range(5, 64):  # 59/64 bins.
            recorder.add(float(centers[k]), np.full(6, .5 * centers[k]))
        residual = np.asarray(recorder.finalize(key())['residual_nm'])
        np.testing.assert_allclose(residual[:5], .5 * centers[5])
        np.testing.assert_allclose(residual[5:, 0], .5 * centers[5:])

    def test_coverage_below_80_percent_is_refused(self):
        centers = (np.arange(64) + .5) / 64
        for count, accepted in ((51, False), (52, True)):  # 79.7% / 81.3%.
            recorder = PassRecorder()
            for k in range(64 - count, 64):
                recorder.add(float(centers[k]), ZERO)
            result = recorder.finalize(key())
            self.assertEqual(result is not None, accepted)
            if not accepted:
                self.assertIn('progress bins', recorder.reason)

    def test_short_move_with_dense_full_span_is_accepted(self):
        # 10 samples over a short nudge fill only 10 of 64 bins.
        recorder = PassRecorder()
        s = np.linspace(.02, 1., 10)
        self.fill(recorder, s, lambda v: vec(j2=-.5 + .3 * v))
        baseline = recorder.finalize(key())
        self.assertIsNotNone(baseline, recorder.reason)
        residual = np.asarray(baseline['residual_nm'])
        centers = (np.arange(64) + .5) / 64
        inside = (centers >= s[0]) & (centers <= s[-1])
        # Bin medians sit at the sample s, not the bin center: half a bin of slope.
        np.testing.assert_allclose(residual[inside, 1], -.5 + .3 * centers[inside], atol=.3 / 128 + 1e-12)
        validate_baseline(json.loads(json.dumps(baseline)), key())

    def test_short_move_needs_samples_start_and_no_large_gap(self):
        cases = {
            'seven samples': np.linspace(0., 1., 7),
            'late start': np.linspace(.06, 1., 12),
            'gap over 0.2': np.r_[np.linspace(0., .3, 6), np.linspace(.51, 1., 6)],
            'unfinished': np.linspace(0., .97, 20),
        }
        for name, s in cases.items():
            with self.subTest(case=name):
                recorder = PassRecorder()
                self.fill(recorder, s, lambda v: ZERO)
                self.assertIsNone(recorder.finalize(key()))
                self.assertIn('progress', recorder.reason)
        recorder = PassRecorder()  # Eight samples, first 3/64, gaps 0.1875: accepted.
        self.fill(recorder, np.r_[3 / 64, 15 / 64, 27 / 64, 39 / 64, 51 / 64, 55 / 64, 59 / 64, 1.], lambda v: ZERO)
        self.assertIsNotNone(recorder.finalize(key()), recorder.reason)
        # A short pass is still refused for over-floor residuals and dropped samples.
        recorder = PassRecorder()
        self.fill(recorder, np.linspace(0., 1., 10), lambda v: vec(j2=3.2))
        self.assertIsNone(recorder.finalize(key()))
        self.assertIn('J2', recorder.reason)
        recorder = PassRecorder()
        self.fill(recorder, np.linspace(0., 1., 10), lambda v: ZERO)
        recorder.add(.5, vec(j1=np.nan))
        self.assertIsNone(recorder.finalize(key()))
        self.assertIn('dropped', recorder.reason)

    def test_unfinished_pass_is_refused(self):
        recorder = PassRecorder()
        self.fill(recorder, np.linspace(0, .979, 500), lambda s: ZERO)
        self.assertIsNone(recorder.finalize(key()))
        self.assertIn('progress 0.979', recorder.reason)
        recorder.add(.98, ZERO)
        self.assertIsNotNone(recorder.finalize(key()))
        self.assertIsNone(PassRecorder().finalize(key()))

    def test_overflow_and_non_finite_samples_refuse_the_pass(self):
        recorder = PassRecorder(capacity=200)
        self.fill(recorder, np.linspace(0, 1, 200), lambda s: ZERO)
        self.assertFalse(recorder.add(1., ZERO))
        self.assertEqual((recorder.count, recorder.dropped), (200, 1))
        self.assertIsNone(recorder.finalize(key()))
        self.assertIn('dropped', recorder.reason)
        recorder.reset()
        self.assertFalse(recorder.add(.5, np.array([0, np.inf, 0, 0, 0, 0])))
        self.assertFalse(recorder.add(float('nan'), ZERO))
        self.assertEqual(recorder.count, 0)
        self.fill(recorder, np.linspace(0, 1, 200), lambda s: ZERO)
        self.assertIsNone(recorder.finalize(key()))

    def test_residual_beyond_model_floor_is_refused(self):
        recorder = PassRecorder()
        self.fill(recorder, np.linspace(0, 1, 400), lambda s: vec(j5=.85 if s > .5 else 0))
        self.assertIsNone(recorder.finalize(key()))
        self.assertIn('J5', recorder.reason)
        self.assertIsNotNone(recorder.finalize(key(), floors=np.full(6, 1.)))

    def test_add_reuses_preallocated_storage(self):
        recorder = PassRecorder()
        s_store, d_store = recorder._s, recorder._d
        d = np.array([.1, .2, .3, .4, .5, .6])
        recorder.add(0., d)
        tracemalloc.start()
        try:
            before = tracemalloc.get_traced_memory()[0]
            for i in range(2000):
                recorder.add(i / 2000, d)
            after = tracemalloc.get_traced_memory()[0]
        finally:
            tracemalloc.stop()
        self.assertLess(after - before, 1024)
        self.assertIs(recorder._s, s_store)
        self.assertIs(recorder._d, d_store)
        np.testing.assert_array_equal(recorder._d[1500], d)
        start = time.perf_counter()
        for i in range(2000):
            recorder.reset() if i % 1000 == 0 else recorder.add(i / 2000, d)
        self.assertLess((time.perf_counter() - start) / 2000, 50e-6)


class ValidateBaselineTests(unittest.TestCase):
    def baseline(self, residual=None, **changes):
        residual = np.zeros((64, 6)) if residual is None else residual
        data = {'version': 1, 'key': key(), 'bins': 64, 'residual_nm': np.asarray(residual).tolist(),
                'spread_nm': np.full((64, 6), .05).tolist(), 'source': 'recorded pass test'}
        data.update(changes)
        return data

    def test_matching_baseline_returns_residual(self):
        residual = np.random.default_rng(1).uniform(-.5, .5, (64, 6))
        out = validate_baseline(self.baseline(residual), key())
        self.assertEqual(out.shape, (64, 6))
        np.testing.assert_allclose(out, residual)

    def test_pose_tolerances(self):
        good = key(q0=[5e-5, .8, .9, 0., .1, -1., 0.], q1=[.2 + 5e-7, .9, 1., .1, .1, -1., 0.])
        validate_baseline(self.baseline(), good)
        for name, bad in (('start pose', key(q0=[2e-4, .8, .9, 0., .1, -1., 0.])),
                          ('end pose', key(q1=[.2, .9, 1., .1, .1, -1., 2e-6])),
                          ('seven', key(q0=[0., .8, .9, 0., .1, -1.])),
                          ('seven', key(q1=None))):
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, name):
                validate_baseline(self.baseline(), bad)

    def test_other_key_fields_must_match(self):
        for field, value in (('mode', 'line'), ('speed', .31), ('tool_identity', 'wingman:pipette'),
                             ('gravity_sha', 'other'), ('hardware_sha', 'other'), ('direction', 'reverse')):
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, field):
                validate_baseline(self.baseline(), key(**{field: value}))
        validate_baseline(self.baseline(), key(speed=.3 + 1e-12))
        with self.assertRaisesRegex(ValueError, 'gravity_sha'):
            validate_baseline(self.baseline(key=key(gravity_sha=None)), key(gravity_sha=None))
        # A pass recorded before the hardware identity existed never applies.
        unkeyed = self.baseline(key={k: v for k, v in key().items() if k != 'hardware_sha'})
        with self.assertRaisesRegex(ValueError, 'hardware_sha'):
            validate_baseline(unkeyed, key())

    def test_malformed_baselines_are_refused(self):
        nan = np.zeros((64, 6)); nan[3, 2] = np.nan
        cases = [None, [], self.baseline(version=2), self.baseline(bins=32),
                 self.baseline(residual_nm=np.zeros((63, 6)).tolist()),
                 self.baseline(residual_nm=nan.tolist()),
                 self.baseline(residual_nm=[[0] * 6] * 63 + [[0] * 5]),
                 self.baseline(spread_nm=np.full((64, 6), -.1).tolist()),
                 self.baseline(spread_nm=None), self.baseline(key=None),
                 self.baseline(residual_nm='zeros')]
        for i, case in enumerate(cases):
            with self.subTest(case=i), self.assertRaises(ValueError):
                validate_baseline(case, key())

    def test_residual_bounded_by_model_floors(self):
        residual = np.zeros((64, 6))
        residual[10] = MODEL_FLOORS_NM
        validate_baseline(self.baseline(residual), key())
        residual[20, 1] = -3.01
        with self.assertRaisesRegex(ValueError, 'J2 residual exceeds'):
            validate_baseline(self.baseline(residual), key())
        with self.assertRaisesRegex(ValueError, 'J1 residual'):
            validate_baseline(self.baseline(np.full((64, 6), .7)), key(), RECORDED_FLOORS_NM)


class LookupTests(unittest.TestCase):
    def test_linear_between_centers_and_held_at_ends(self):
        residual = np.outer(np.arange(64.), [1, 2, 3, 4, 5, 6])
        centers = (np.arange(64) + .5) / 64
        for k in (0, 7, 63):
            np.testing.assert_allclose(lookup(residual, centers[k]), residual[k])
        np.testing.assert_allclose(lookup(residual, (centers[7] + centers[8]) / 2), residual[7] + .5 * residual[1])
        np.testing.assert_allclose(lookup(residual, centers[7] + .25 / 64), residual[7] + .25 * residual[1])
        for s, k in ((0., 0), (-1., 0), (.005, 0), (1., 63), (2., 63), (.999, 63)):
            np.testing.assert_allclose(lookup(residual, s), residual[k])

    def test_out_argument_and_single_bin(self):
        residual = np.outer(np.arange(64.), np.ones(6))
        out = np.empty(6)
        self.assertIs(lookup(residual, .5, out=out), out)
        np.testing.assert_allclose(out, 31.5)
        one = np.ones((1, 6))
        np.testing.assert_allclose(lookup(one, .3), 1.)
        self.assertIs(lookup(one, .3, out=out), out)


def gravity_profile():
    data = json.loads((ROOT / 'config/gravity.example.json').read_text())
    data['loads']['link6'].update(mass_kg=.4, com_m=[.01, -.008, .025], source='Synthetic test load')
    return data


class TcpJacobianTests(unittest.TestCase):
    """Analytic Jacobian from the gravity worker frames vs finite differences of tcp_pose."""

    @classmethod
    def setUpClass(cls):
        from rebot_planner.gravity import GravityModel
        from rebot_planner.model import RobotModel
        from rebot_planner.tool_loads import tool_scene
        dock = json.loads((ROOT / 'docs/hardware/wingman-dock-reference-2026-11-30.json').read_text())['q']
        scene = tool_scene({'configuration': 'adapter', 'attachment': 'attached',
                            'dock': {'name': 'docked', 'q': dock}, 'loads': {'adapter': {
                                'mass_kg': .156, 'com_m': [.01, -.02, .025],
                                'inertia_kg_m2': (np.eye(3) * .156 * .001).tolist(),
                                'source': 'Synthetic test fixture'}}})
        cls.models = [RobotModel(tool='wingman'), RobotModel(tool='wingman', tool_scene=scene)]
        cls.gravity = [GravityModel(model, gravity_profile()) for model in cls.models]
        cls.GravityModel = GravityModel
        from rebot_planner import gravity as gravity_module
        cls.gravity_module = gravity_module

    def poses(self):
        rng = np.random.default_rng(7)
        return [np.r_[0., 1.2, 1.6, 0., 0., 0., 0.], np.r_[.81, 1.416, .9175, -1.0086, .007, -1.8304, 0.],
                *[np.r_[rng.uniform(-1, 1), rng.uniform(.3, 1.6), rng.uniform(.3, 1.6),
                        rng.uniform(-1.5, 1.5, 3), 0.] for _ in range(4)]]

    def test_jacobian_matches_finite_differences_of_tcp_pose(self):
        self.assertEqual([m.tcp_link for m in self.models], ['wingman_tcp', 'tool_tcp'])
        for model, gravity in zip(self.models, self.gravity):
            for q in self.poses():
                with self.subTest(tcp=model.tcp_link, q=q.round(3).tolist()):
                    effort, energy, jacobian = gravity.evaluate_with_jacobian(q)
                    self.assertEqual(jacobian.shape, (3, 6))
                    numeric = np.empty((3, 6))
                    for j in range(6):
                        step = np.zeros(7); step[j] = 1e-6
                        numeric[:, j] = (np.subtract(model.tcp_pose(q + step)['xyz'],
                                                     model.tcp_pose(q - step)['xyz']) / 2e-6)
                    np.testing.assert_allclose(jacobian, numeric, atol=2e-7)
                    old_effort, old_energy = gravity.evaluate(q)
                    self.assertIsInstance(old_effort, list)
                    self.assertIsInstance(old_energy, float)
                    np.testing.assert_allclose(effort, old_effort, atol=0)
                    self.assertEqual(energy, old_energy)

    def test_force_map_inverts_jacobian_transpose(self):
        # Damped least squares: P J^T f = U diag(s^2 / (s^2 + lambda^2)) U^T f, so a
        # true TCP force reads exactly in well-conditioned directions and scaled
        # down where the singular value is comparable to the damping.
        damping = self.gravity_module.FORCE_MAP_DAMPING_M
        self.assertEqual(damping, .04)
        rng = np.random.default_rng(11)
        for q in self.poses()[:4]:
            jacobian = self.gravity[0].evaluate_with_jacobian(q)[2]
            p_map = self.GravityModel.force_map(jacobian)
            self.assertEqual(p_map.shape, (3, 6))
            u, sigma, _ = np.linalg.svd(jacobian, full_matrices=False)
            force = rng.normal(0, 10, 3)
            expected = u @ (sigma ** 2 / (sigma ** 2 + damping ** 2) * (u.T @ force))
            np.testing.assert_allclose(p_map @ (jacobian.T @ force), expected, rtol=1e-9, atol=1e-9)
            # Directions with sigma >> damping read the force almost exactly.
            strong = u[:, 0]
            self.assertGreater(sigma[0], .3)
            np.testing.assert_allclose(p_map @ (jacobian.T @ (10 * strong)), 10 * strong, atol=.2)
            np.testing.assert_allclose(self.GravityModel.force_map(jacobian, 1e-9) @ (jacobian.T @ force),
                                       force, rtol=1e-6, atol=1e-6)

    def test_force_map_is_bounded_when_singular(self):
        damping = self.gravity_module.FORCE_MAP_DAMPING_M
        singular = np.zeros((3, 6))
        singular[0, 0] = .3
        p_map = self.GravityModel.force_map(singular)
        self.assertTrue(np.isfinite(p_map).all())
        np.testing.assert_allclose(p_map @ (singular.T @ [10., 0, 0]), [10 * .09 / (.09 + damping ** 2), 0, 0],
                                   rtol=1e-12)
        self.assertEqual(np.abs(p_map[1:]).max(), 0.)
        self.assertLessEqual(np.abs(self.GravityModel.force_map(np.full((3, 6), 1e-9))).max(), 1e-2)
        with self.assertRaisesRegex(ValueError, '3x6'):
            self.GravityModel.force_map(np.zeros((6, 3)))
        # Gain cap: the spectral norm never exceeds 1 / (2 * damping) = 12.5 N per
        # N·m, including the worst case sigma == damping and near-singular wrists.
        cap = 1 / (2 * damping)
        for sigma in (damping, 1e-4, .004, .053, .5):
            p_map = self.GravityModel.force_map(np.hstack([sigma * np.eye(3), np.zeros((3, 3))]))
            self.assertLessEqual(np.linalg.norm(p_map, 2), cap * (1 + 1e-12))
        rng = np.random.default_rng(5)
        wrists = [np.r_[rng.uniform(-1.5, 1.5), rng.uniform(.1, 1.6), rng.uniform(.3, 1.3),
                        rng.uniform(-3, 3), rng.choice([-1, 1]) * rng.uniform(1.5, 1.6), rng.uniform(-3, 3), 0.]
                  for _ in range(6)]
        for q in [*self.poses(), *wrists, np.r_[.87, .39, 1.12, .1, -1.53, 4.18, 0.]]:
            with self.subTest(q=q.round(3).tolist()):
                jacobian = self.gravity[0].evaluate_with_jacobian(q)[2]
                self.assertLessEqual(np.linalg.norm(self.GravityModel.force_map(jacobian), 2), cap * (1 + 1e-12))

    def test_force_map_does_not_amplify_residuals_at_folded_home(self):
        # Near folded Home the TCP sits close to the J2 axis (sigma_min ~0.053 m).
        # With the old 1e-3 m damping 1 N·m on J2 read as 14.4 N and on J4 as
        # 12.2 N, so free-air model residuals there tripped the 15 N guard.
        profile = json.loads((ROOT / 'public/robot/joint_profile.json').read_text())
        q = np.r_[np.asarray(profile['home_reference']['q'], dtype=float)[:6], 0.]
        jacobian = self.gravity[0].evaluate_with_jacobian(q)[2]
        self.assertLess(np.linalg.svd(jacobian, compute_uv=False)[-1], .06)
        columns = np.linalg.norm(self.GravityModel.force_map(jacobian), axis=0)
        self.assertLessEqual(columns[1], 12.5)
        self.assertLessEqual(columns[3], 12.5)
        self.assertGreater(np.linalg.norm(self.GravityModel.force_map(jacobian, 1e-3), axis=0)[1], 14.)
        # A representative free-air residual (refit J2/J4 error) stays below 15 N.
        residual = np.array([0., .7, 0., .5, 0., 0.])
        self.assertLess(np.linalg.norm(self.GravityModel.force_map(jacobian) @ residual), 15. * .8)


if __name__ == '__main__':
    unittest.main()
