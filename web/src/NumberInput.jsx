import React, { useId, useState } from "react";

const decimal = /^[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?$/;
const display = n => n == null ? "" : String(Number(Number(n).toPrecision(6)));

// A text field has no wheel or arrow-key stepping. Keep unfinished input local
// so typing a sign, decimal, or exponent never edits a plan or creates history.
export function Numeric({ value, set, min, max, integer, optional, validate, ...props }) {
  const [draft, setDraft] = useState(null);
  const [error, setError] = useState("");
  const id = useId();
  function commit() {
    if (draft == null) return;
    const raw = draft.trim().replace("−", "-");
    setDraft(null);
    if (optional && raw === "") { set(undefined); return; }
    const n = Number(raw);
    const problem = !decimal.test(raw) || !Number.isFinite(n) ? "Enter a number"
      : integer && !Number.isInteger(n) ? "Enter a whole number"
      : min === Number.MIN_VALUE && n <= 0 ? "Use a positive value"
      : n < min ? "Minimum " + display(min)
      : n > max ? "Maximum " + display(max)
      : validate?.(n);
    if (problem) {
      setError((draft.trim() || "Blank") + " · " + problem + " · unchanged");
      return;
    }
    set(n);
  }
  return <>
    <input title={value == null ? undefined : String(value)} {...props} type="text" inputMode={integer ? "numeric" : "decimal"} autoComplete="off"
      aria-describedby={error ? id : undefined} value={draft ?? display(value)}
      onFocus={() => setError("")} onChange={e => setDraft(e.target.value)} onBlur={commit}
      onKeyDown={e => {
        if (e.key === "Enter" && !e.nativeEvent.isComposing) {
          e.preventDefault();
          e.currentTarget.blur();
        } else if (e.key === "Escape") setDraft(null);
      }} />
    {error && <span id={id} role="alert" className="number-error">{error}</span>}
  </>;
}
