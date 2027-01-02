const cubeOutline = 'M12 2.5 21 7.5v9L12 21l-9-4.5v-9Z M3 7.5l9 4.5 9-4.5 M12 12v9';
const faces = {
  plan: 'M12 2.5l9 5-9 4.5-9-4.5Z',
  front: 'M3 7.5l9 4.5v9l-9-4.5Z',
  side: 'M12 12l9-4.5v9L12 21Z',
};

function viewCube(face?: keyof typeof faces) {
  return <>{face && <path d={faces[face]} fill="currentColor" fillOpacity=".42" stroke="none" />}<path d={cubeOutline} /></>;
}

const historyArrow = 'M20 17a8 8 0 0 0-13-8l-3 3m0-7v7h7';
const symbols = {
  trash: <path d="M3 6h18M9 6V3h6v3M6 6l1 15h10l1-15M10 10v7m4-7v7" />,
  home: <path d="M2 11 12 3l10 8M5 9v12h5v-7h4v7h5V9" />,
  up: <path d="M12 21V4m-7 7 7-7 7 7" />,
  open: <path d="M3 17V5h6l2 3h8v3 M3 19l3-8h16l-3 8Z" />,
  save: <path d="M4 3h12l4 4v14H4Z M8 3v6h8V3 M8 21v-8h8v8" />,
  saveAs: <path d="M19 10V7l-4-4H4v17h6 M8 3v5h7V3 M8 20v-7h4 M13 16l6.5-6.5 2.5 2.5-6.5 6.5-3.5 1Z" />,
  undo: <path d={historyArrow} />,
  redo: <path d={historyArrow} transform="translate(24 0) scale(-1 1)" />,
  results: <path d="M3 3v17h18 M6 15l4-5 4 2.5L20 5" />,
  more: <path strokeWidth="3.5" d="M5 12h.01M12 12h.01M19 12h.01" />,
  copy: <path d="M8 8h12v13H8z M4 16V4h11" />,
  refresh: <path d="M20 10a8 8 0 1 0 0 5 M20 4v6h-6" />,
  back: <path d="M20 12H4m7-7-7 7 7 7" />,
  run: <path d="m7 4 13 8-13 8Z" fill="currentColor" />,
  cancel: <rect x="5" y="5" width="14" height="14" rx="1" fill="currentColor" />,
  clear: <path d="m6 6 12 12 M18 6 6 18" />,
  passed: <><circle cx="12" cy="12" r="9" /><path d="m7.5 12 3 3 6-6.5" /></>,
  failed: <><circle cx="12" cy="12" r="9" /><path d="m9 9 6 6m0-6-6 6" /></>,
  not_checked: <circle cx="12" cy="12" r="8" />,
  stopped: <><path d="M8 3h8l5 5v8l-5 5H8l-5-5V8Z" /><path d="M8 12h8" /></>,
  info: <><circle cx="12" cy="12" r="9" /><path d="M12 11v5.5 M12 7.5h.01" /></>,
  overview: viewCube(),
  side: viewCube('side'),
  plan: viewCube('plan'),
  front: viewCube('front'),
  solid: <><path d={faces.plan} fill="currentColor" fillOpacity=".35" /><path d={faces.front} fill="currentColor" fillOpacity=".65" /><path d={faces.side} fill="currentColor" /></>,
  xray: <><path d={cubeOutline} /><path d="M12 3v9m-9 4.5L12 12l9 4.5" strokeDasharray="2 3" opacity=".7" /></>,
  hidden: <><path d={cubeOutline} opacity=".45" /><path d="M3 21 21 3" /></>,
  joints: <><ellipse cx="12" cy="12" rx="8" ry="5" transform="rotate(-35 12 12)" /><path d="M6 3.5 18 20.5" /></>,
  forces: <><path d="M5 17 19 7" /><path fill="currentColor" d="m5 14 3 3-3 3-3-3zM19 4l3 3-3 3-3-3z" /></>,
  frames: <><path d="M12 10 3 5m1 4L3 5h4" stroke="var(--axis-x)" />
    <path d="m12 10 9-5m-4 0h4l-1 4" stroke="var(--axis-y)" />
    <path d="M12 10v11m-3-3 3 3 3-3" stroke="var(--axis-z)" /></>,
  centerOfMass: <><circle cx="12" cy="12" r="9" /><path d="M3 12h18M12 3v18" /></>,
};

export type ToolbarIconName = keyof typeof symbols;

export function ToolbarIcon({ name }: { name: ToolbarIconName }) {
  return <svg aria-hidden="true" focusable="false" width="18" height="18" viewBox="0 0 24 24"
    fill="none" stroke="currentColor" strokeWidth="1.8" strokeLinecap="round" strokeLinejoin="round">{symbols[name]}</svg>;
}
