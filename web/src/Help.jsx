import React, { useId, useState } from "react";
import { createPortal } from "react-dom";

// Render outside scrolling panels so help stays readable at the viewport edge.
export default function Help({ label = "Info", children }) {
  const id = useId();
  const [position, setPosition] = useState(null);
  function show(event) {
    const rect = event.currentTarget.getBoundingClientRect();
    const width = Math.min(320, window.innerWidth - 24);
    setPosition({ host: event.currentTarget.closest("dialog") ?? document.body, style: { width, left: Math.max(12, Math.min(rect.left, window.innerWidth - width - 12)),
      ...(rect.top > window.innerHeight / 2
        ? { bottom: window.innerHeight - rect.top + 8 }
        : { top: rect.bottom + 8 }) } });
  }
  return <>
    <button type="button" className="help-trigger" aria-describedby={position ? id : undefined}
      onMouseEnter={show} onMouseLeave={() => setPosition(null)}
      onFocus={show} onBlur={() => setPosition(null)}
      onClick={show}
      onKeyDown={event => { if (event.key === "Escape") { setPosition(null); } }}>
      {label} <span aria-hidden="true">ⓘ</span>
    </button>
    {position && createPortal(<div id={id} role="tooltip" className="help-tooltip" style={position.style}>{children}</div>, position.host)}
  </>;
}
