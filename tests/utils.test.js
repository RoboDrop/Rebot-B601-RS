import test from 'node:test';
import assert from 'node:assert/strict';
import { isPlannerBusy } from '../web/src/utils.js';

test('only transient planner contention is retried as busy', () => {
  assert.ok(isPlannerBusy('Planner is busy; try again when the current request completes'));
  assert.ok(isPlannerBusy('Planning worker is busy'));
  assert.ok(!isPlannerBusy('Pose exceeds this Rebot\'s measured joint limits'));
  assert.ok(!isPlannerBusy('Pause planning while hardware is active'));
  assert.ok(!isPlannerBusy(undefined));
});
