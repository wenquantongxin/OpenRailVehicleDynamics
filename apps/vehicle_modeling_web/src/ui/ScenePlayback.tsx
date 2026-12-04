import { useEffect, useState } from 'react';

import type { ResultCurvesSession } from '../session/result_curves_session.ts';
import { RecordedSceneViewport } from './RecordedSceneViewport.tsx';

const seconds = new Intl.NumberFormat('en', { maximumFractionDigits: 9, useGrouping: false });

export function CursorTimeInput({ session }: { session: ResultCurvesSession }) {
  const [draft, setDraft] = useState<string | null>(null);
  const { cursor, window: [start, end] } = session.state;
  return <label className="result-jump">
    <span>Jump to <span className="zh">跳到</span></span>
    <input type="number" step="any" min={start} max={end} value={draft ?? seconds.format(cursor)}
      aria-label="Jump to time (s) 跳到时刻 (s)" onChange={(event) => setDraft(event.target.value)}
      onBlur={(event) => {
        const input = event.currentTarget;
        if (draft !== null && draft !== '' && input.validity.valid) void session.setCursor(input.valueAsNumber);
        setDraft(null);
      }}
      onKeyDown={(event) => {
        if (event.key === 'Enter' && event.currentTarget.reportValidity()) event.currentTarget.blur();
      }} />
    <span>s</span>
  </label>;
}

export function ScenePlayback({ session }: { session: ResultCurvesSession }) {
  const { playing, speed, scene, frame } = session.state;
  const [expanded, setExpanded] = useState(true);
  useEffect(() => () => session.pause(), [session]);
  useEffect(() => {
    if (!playing) return;
    let last = performance.now();
    let request = requestAnimationFrame(tick);
    function tick() {
      const now = performance.now();
      void session.advancePlayback((now - last) / 1000);
      last = now;
      if (session.state.playing) request = requestAnimationFrame(tick);
    }
    return () => cancelAnimationFrame(request);
  }, [session, playing]);

  return <section className="scene-playback" aria-label="Playback 回放">
    <header>
      <button type="button" className="playback-disclosure" aria-expanded={expanded} aria-controls="playback-view"
        onClick={() => setExpanded(!expanded)}>Playback <span className="zh">回放</span></button>
      <button type="button" className="chip primary" disabled={!scene}
        onClick={() => playing ? session.pause() : session.play()}>
        {playing ? <>Pause <span className="zh">暂停</span></> : <>Play <span className="zh">播放</span></>}
      </button>
      <label>Speed <span className="zh">倍速</span> <select value={speed} aria-label="Speed 倍速"
        onChange={(event) => session.setSpeed(Number(event.target.value))}>
        {[0.25, 0.5, 1, 2, 4].map((rate) => <option key={rate} value={rate}>{rate}×</option>)}
      </select></label>
      <span className="playback-frame">Frame <span className="zh">帧时刻</span> <output aria-label="Frame time (s) 帧时刻 (s)">
        {frame ? `${seconds.format(frame.time_seconds)} s` : '—'}</output></span>
    </header>
    <div id="playback-view" hidden={!expanded}>
      {scene && <RecordedSceneViewport scene={scene} frame={frame} />}
    </div>
  </section>;
}
