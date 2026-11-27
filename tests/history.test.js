import test from 'node:test';
import assert from 'node:assert/strict';
import { createHistory } from '../web/src/history.js';

test('one drag is one undo step; redo restores its final pose', () => {
  const history = createHistory();
  history.begin();
  history.record('before'); history.record('middle'); history.record('later'); history.end();
  assert.equal(history.undo('after'), 'before');
  assert.equal(history.canUndo, false);
  assert.equal(history.redo('before'), 'after');
});
test('new edits discard redo and history has a bounded size', () => {
  const history = createHistory(2);
  history.record(0); history.record(1); history.record(2);
  assert.equal(history.undo(3), 2);
  assert.equal(history.undo(2), 1);
  assert.equal(history.undo(1), null);
  history.record(1);
  assert.equal(history.canRedo, false);
});
test('empty gestures do not swallow the next edit', () => {
  const history = createHistory();
  history.begin(); history.end(); history.record('before');
  assert.equal(history.undo('after'), 'before');
});
