import React from "react";

export default function NumberInput({ onChange, ...props }) {
  const value = Number(props.value);
  const step = Number(props.step ?? 1);
  function adjust(direction) {
    const next = Math.max(Number(props.min ?? -Infinity),
      Math.min(Number(props.max ?? Infinity), value + direction * step));
    onChange({ target: { value: String(Number(next.toFixed(6))) } });
  }
  return <span className="number-control">
    <button type="button" aria-label={`Decrease ${props["aria-label"]}`}
      disabled={props.disabled || props.value === "" || value <= Number(props.min ?? -Infinity)}
      onClick={() => adjust(-1)}>−</button>
    <input {...props} type="number" onChange={onChange} />
    <button type="button" aria-label={`Increase ${props["aria-label"]}`}
      disabled={props.disabled || props.value === "" || value >= Number(props.max ?? Infinity)}
      onClick={() => adjust(1)}>+</button>
  </span>;
}
