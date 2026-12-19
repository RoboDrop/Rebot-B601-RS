import React, { useId } from 'react';
import { ACTIONS } from '../controller.js';

// Original vector drawing. Layout follows Nintendo's Switch 2 Pro Controller diagram.
// https://www.nintendo.com/ph/hardware/switch2/accessories/controller.html
export default function ControllerDrawing({ mapping, sample }) {
  const id = useId().replace(/:/g, ''), held = new Set(sample.buttons || []);
  const fill = name => `url(#${id}-${name})`;
  const button = (key, x, y, text, radius = 20, square = false) => <g className={`pad-button ${held.has(key) ? 'pressed' : ''}`} key={key}>
    {square ? <rect className="pad-key" x={x-radius} y={y-radius} width={2*radius} height={2*radius} rx="4" />
      : <circle className="pad-key" cx={x} cy={y} r={radius} />}
    <text className="pad-symbol" x={x} y={y+1}>{text}</text><title>{key + ": " + ACTIONS[mapping.buttons[key]]}</title>
  </g>;
  const stick = (side, x, y) => <g className={`pad-stick ${held.has(side === 'l' ? 'LS' : 'RS') ? 'pressed' : ''}`}>
    <circle cx={x} cy={y} r="49" fill={fill('well')} />
    <circle cx={x} cy={y} r="38" fill="#111517" stroke="#51565a" strokeWidth="2" />
    <g transform={`translate(${(sample.axes?.[side+'x'] || 0)*12} ${(sample.axes?.[side+'y'] || 0)*12})`}>
      <circle cx={x} cy={y} r="33" fill={fill('stick')} stroke="#101415" strokeWidth="3" />
      <circle cx={x} cy={y} r="26" fill={fill('cap')} stroke="#676d70" strokeWidth="1.4" />
      <circle className="stick-live" cx={x} cy={y} r="30" fill="none" />
    </g>
  </g>;
  const axis = key => {
    const { command, invert } = mapping.axes[key];
    if (command === 'none') return 'Unassigned';
    const name = command === 'gripper' ? 'Fingers' : command.toUpperCase();
    return key.endsWith('x') ? `← ${name}${invert ? '+' : '−'} / ${name}${invert ? '−' : '+'} →`
      : `↑ ${name}${invert ? '+' : '−'} / ${name}${invert ? '−' : '+'} ↓`;
  };
  const action = key => ACTIONS[mapping.buttons[key]];
  const callout = (x, y, heading, lines, end = false) => <g className={`pad-callout ${end ? 'right' : ''}`}>
    <text className="callout-title" x={x} y={y}>{heading}</text>
    {lines.map((line, i) => <text className="callout-value" x={x} y={y+22+i*18} key={i}>{line}</text>)}
  </g>;
  return <svg className="controller-drawing" viewBox="0 0 800 440" role="img" aria-label="Switch 2 Pro Controller: live buttons, sticks, and editable robot commands">
    <defs>
      <linearGradient id={`${id}-body`} x1="0" y1="0" x2=".25" y2="1"><stop stopColor="#51565a"/><stop offset=".13" stopColor="#2b3033"/><stop offset=".65" stopColor="#171b1e"/><stop offset="1" stopColor="#303438"/></linearGradient>
      <linearGradient id={`${id}-face`} x1="0" y1="0" x2="0" y2="1"><stop stopColor="#3a4044"/><stop offset="1" stopColor="#1c2023"/></linearGradient>
      <radialGradient id={`${id}-well`}><stop offset=".6" stopColor="#111517"/><stop offset=".78" stopColor="#33393c"/><stop offset=".9" stopColor="#454b4e"/><stop offset="1" stopColor="#252a2d"/></radialGradient>
      <linearGradient id={`${id}-stick`} x2="0" y2="1"><stop stopColor="#646b6f"/><stop offset="1" stopColor="#242a2e"/></linearGradient>
      <linearGradient id={`${id}-cap`} x2="0" y2="1"><stop stopColor="#454d52"/><stop offset="1" stopColor="#30373c"/></linearGradient>
      <linearGradient id={`${id}-rim`} x2="0" y2="1"><stop stopColor="#e2e5e5"/><stop offset="1" stopColor="#929b9e"/></linearGradient>
    </defs>
    <ellipse cx="402" cy="369" rx="210" ry="15" fill="#071014" opacity=".5" />
    <g transform="translate(180 58) scale(.82)">
      <path d="M57 47 Q67 7 116 2 Q146-2 175 10 L175 39Z M367 10 Q397-2 427 4 Q473 10 486 48 L367 39Z" fill={fill('rim')} />
      <path d="M54 52 C72 12 111 9 172 8 H366 C429 8 470 14 488 49 C512 103 525 202 540 313 C545 355 520 382 489 386 C462 389 448 366 429 332 L404 282 Q400 274 386 274 H153 Q137 274 132 283 L109 331 C90 369 77 389 50 386 C15 381-2 359 2 321 C10 215 25 113 54 52Z" fill={fill('body')} stroke="#11191d" strokeWidth="2" />
      <path d="M60 57 C81 25 116 18 175 18 H366 C427 18 463 27 482 57 C500 88 500 147 473 196 C447 245 420 262 379 263 H163 C113 263 77 236 58 193 C38 147 38 94 60 57Z" fill={fill('face')} stroke="#101719" strokeWidth="1.5" />
      <path d="M64 48 C94 12 139 13 181 13 H361 C421 13 457 22 481 47" fill="none" stroke="#8e9698" strokeWidth="2" opacity=".5" />
      {stick('l',125,117)}{stick('r',335,196)}
      {button('minus',205,76,'−',12)}{button('plus',335,76,'+',12)}
      <text className="pad-brand" x="270" y="47">SWITCH 2</text><text className="pad-brand-sub" x="270" y="63">PRO CONTROLLER</text>
      {button('X',410,80,'X')}{button('Y',367,118,'Y')}{button('A',453,118,'A')}{button('B',410,156,'B')}
      <g className="pad-dpad"><path d="M179 151 H205 V179 H233 V205 H205 V233 H179 V205 H151 V179 H179Z" fill="#0b1114" stroke="#555e61" strokeWidth="3" />
        {button('up',192,166,'▴',11,true)}{button('down',192,218,'▾',11,true)}
        {button('left',166,192,'◂',11,true)}{button('right',218,192,'▸',11,true)}
        <rect x="180" y="180" width="24" height="24" fill="#242b2f" />
      </g>
      {button('capture',237,118,'○',10,true)}{button('home',303,117,'⌂',12)}
      <rect x="260" y="224" width="22" height="22" rx="4" fill="#11191c" stroke="#414b50"/><text className="pad-c" x="271" y="236">C</text>
      <g className={`pad-shoulder ${held.has('L') || held.has('ZL') ? 'pressed' : ''}`}><path d="M69 35 Q97 9 153 13"/><text x="107" y="30">L / ZL</text></g>
      <g className={`pad-shoulder ${held.has('R') || held.has('ZR') ? 'pressed' : ''}`}><path d="M389 13 Q446 9 475 35"/><text x="434" y="30">R / ZR</text></g>
    </g>
    <g className="pad-leaders"><path d="M153 153 H238 M155 272 H286 L321 224 M567 245 H627 M153 54 H215 L239 80 M647 54 H596 L569 80"/></g>
    {callout(20,38,'L1 / R1 · L / R',[action('L'),action('R')])}
    {callout(780,38,'L2 / R2 · ZL / ZR',[action('ZL'),action('ZR')],true)}
    {callout(20,139,'LEFT STICK',[axis('ly'),mapping.axes.lx.command === 'none' ? '← → Unassigned' : axis('lx')])}
    {callout(780,122,'POINTS & CONTROLS',[`A · ${action('A')}`,`X · ${action('X')}`,`B · ${action('B')}`,`Y · ${action('Y')}`],true)}
    {callout(20,250,'D-PAD',[`← ${action('left')}`,`↑ ${action('up')}`,`→ ${action('right')}`,`↓ ${action('down')}`])}
    {callout(780,233,'RIGHT STICK',[axis('rx'),axis('ry')],true)}
    <text className="pad-bottom" x="400" y="412">− {action('minus')}    + {action('plus')}</text>
    <text className="pad-back" x="400" y="433">BACK BUTTONS · GL {action('GL')} / GR {action('GR')}</text>
  </svg>;
}
