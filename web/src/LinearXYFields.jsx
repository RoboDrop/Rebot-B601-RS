import React, { useEffect, useRef, useState } from "react";

function Millimeters({ value, label, disabled, onChange }) {
  const format = n => String(Number((n * 1000).toFixed(3)));
  const [text, setText] = useState(() => format(value));
  const focused = useRef(false);
  useEffect(() => { if (!focused.current) setText(format(value)); }, [value]);
  const valid = text.trim() !== "" && Number.isFinite(Number(text)) && Math.abs(Number(text)) <= 1000;
  return <input type="number" min="-1000" max="1000" step="1"
    aria-label={label} aria-invalid={!valid} disabled={disabled} value={text}
    onFocus={() => { focused.current = true; }}
    onBlur={() => { focused.current = false; setText(format(value)); }}
    onKeyDown={e => { if (e.key === "Enter") e.currentTarget.blur(); }}
    onChange={e => {
      const raw = e.target.value, n = e.target.valueAsNumber;
      setText(raw);
      if (Number.isFinite(n) && Math.abs(n) <= 1000) onChange(n / 1000);
    }} />;
}

export default function LinearXYFields({ step, index, disabled, onChange }) {
  return <div className="linear-xy-fields">
    <div className="linear-xy-inputs">
      {["X", "Y"].map((axis, i) => <label key={axis}>
        Δ{axis}<Millimeters value={step.delta_xy[i]} label={`Step ${index + 1} ${axis} displacement millimeters`}
          disabled={disabled} onChange={value => onChange(step.delta_xy.map((n, j) => j === i ? value : n))} />
        <span>mm</span>
      </label>)}
    </div>
    <p>Z + orientation locked</p>
    <small>Straight line in robot-base XY. Holds the height, orientation and finger travel at the start of this step.</small>
  </div>;
}
