// Immutable document snapshots; a continuous pointer gesture is one undo step.
export function createHistory(limit = 80) {
  const past = [], future = [];
  let grouping = false, recorded = false;
  return {
    begin() { grouping = true; recorded = false; },
    end() { grouping = false; recorded = false; },
    record(value) {
      if (grouping && recorded) return;
      past.push(value);
      if (past.length > limit) past.shift();
      future.length = 0;
      recorded = true;
    },
    undo(current) {
      if (!past.length) return null;
      future.push(current);
      grouping = recorded = false;
      return past.pop();
    },
    redo(current) {
      if (!future.length) return null;
      past.push(current);
      grouping = recorded = false;
      return future.pop();
    },
    get canUndo() { return past.length > 0; },
    get canRedo() { return future.length > 0; },
  };
}
