import { useCallback, useEffect, useRef, useState } from 'react';
import { ArrowDown, ArrowLeft, ArrowRight, ArrowUp, Square } from 'lucide-react';
import { api } from '../api';
import { useAction } from '../components/Toast';
import { useInterval } from '../useRobot';
import { MODE_NAMES, type RobotState } from '../types';

type Dir = 'fwd' | 'back' | 'left' | 'right';
const KEYMAP: Record<string, Dir> = {
  w: 'fwd', arrowup: 'fwd', s: 'back', arrowdown: 'back', a: 'left', arrowleft: 'left', d: 'right', arrowright: 'right',
};
const COLORS = ['red', 'green', 'blue', 'yellow'] as const;
const SWATCH: Record<string, string> = { red: 'bg-red-600', green: 'bg-green-600', blue: 'bg-blue-600', yellow: 'bg-yellow-500' };

export default function Control({ state: s }: { state: RobotState | null }) {
  const act = useAction();
  const [speed, setSpeed] = useState(0.3);
  const [turn, setTurn] = useState(0.8);
  const held = useRef(new Set<Dir>());
  const [heldView, setHeldView] = useState<Dir[]>([]);
  const wasDriving = useRef(false);
  const mode = s?.telemetry?.mode ?? 0;

  const update = () => setHeldView([...held.current]);
  const press = useCallback((d: Dir) => { held.current.add(d); update(); }, []);
  const release = useCallback((d?: Dir) => {
    if (d) held.current.delete(d); else held.current.clear();
    update();
  }, []);

  // 10 Hz command stream while any direction is held (commands carry a 0.3 s TTL).
  useInterval(() => {
    const h = held.current;
    const v = (h.has('fwd') ? speed : 0) - (h.has('back') ? speed : 0);
    const w = (h.has('left') ? turn : 0) - (h.has('right') ? turn : 0);
    if (h.size > 0) {
      wasDriving.current = true;
      api.cmd(v, w).catch(() => {});
    } else if (wasDriving.current) {
      wasDriving.current = false;
      api.cmd(0, 0).catch(() => {});
    }
  }, 100);

  useEffect(() => {
    const down = (e: KeyboardEvent) => {
      if ((e.target as HTMLElement)?.tagName === 'INPUT') return;
      const d = KEYMAP[e.key.toLowerCase()];
      if (d) { e.preventDefault(); press(d); }
      if (e.key === ' ') { e.preventDefault(); release(); api.cmd(0, 0).catch(() => {}); }
    };
    const up = (e: KeyboardEvent) => { const d = KEYMAP[e.key.toLowerCase()]; if (d) release(d); };
    const blur = () => release();
    window.addEventListener('keydown', down);
    window.addEventListener('keyup', up);
    window.addEventListener('blur', blur);
    document.addEventListener('visibilitychange', blur);
    return () => {
      window.removeEventListener('keydown', down);
      window.removeEventListener('keyup', up);
      window.removeEventListener('blur', blur);
      document.removeEventListener('visibilitychange', blur);
      held.current.clear();
      api.cmd(0, 0).catch(() => {});
    };
  }, [press, release]);

  // Camera: poll ~3 Hz while this page is mounted.
  const [cam, setCam] = useState<string | null>(null);
  useInterval(async () => {
    try {
      const r = await fetch('/api/camera.jpg', { cache: 'no-store' });
      if (r.status !== 200) { setCam(null); return; }
      const url = URL.createObjectURL(await r.blob());
      setCam((old) => { if (old) URL.revokeObjectURL(old); return url; });
    } catch { setCam(null); }
  }, 330);

  const padBtn = (d: Dir, Icon: typeof ArrowUp, cls: string) => (
    <button
      className={`${cls} w-16 h-16 rounded-xl flex items-center justify-center select-none touch-none ${heldView.includes(d) ? 'bg-sky-600' : 'bg-slate-800 hover:bg-slate-700'}`}
      onPointerDown={(e) => { (e.target as HTMLElement).setPointerCapture?.(e.pointerId); press(d); }}
      onPointerUp={() => release(d)} onPointerCancel={() => release(d)} onPointerLeave={() => release(d)}
    >
      <Icon />
    </button>
  );

  return (
    <div className="grid gap-4 lg:grid-cols-2">
      <div className="space-y-4">
        <div className="card">
          <div className="label mb-2">Control mode</div>
          <div className="flex flex-wrap gap-2">
            {MODE_NAMES.map((name, i) => (
              <button key={name} onClick={() => act(api.mode(i), `mode → ${name}`)}
                className={mode === i ? 'btn-primary' : 'btn'}>{name}</button>
            ))}
          </div>
          {mode !== 1 && <p className="text-xs text-amber-400 mt-2">Manual driving only works in MANUAL mode.</p>}
        </div>
        <div className="card">
          <div className="label mb-3">Drive (hold buttons, or W/A/S/D · arrows · space = stop)</div>
          <div className="flex gap-8 items-center flex-wrap">
            <div className="grid grid-cols-3 gap-2 w-max">
              {padBtn('fwd', ArrowUp, 'col-start-2')}
              {padBtn('left', ArrowLeft, 'col-start-1 row-start-2')}
              <button className="col-start-2 row-start-2 w-16 h-16 rounded-xl bg-slate-700 hover:bg-slate-600 flex items-center justify-center"
                onClick={() => { release(); api.cmd(0, 0).catch(() => {}); }}><Square /></button>
              {padBtn('right', ArrowRight, 'col-start-3 row-start-2')}
              {padBtn('back', ArrowDown, 'col-start-2 row-start-3')}
            </div>
            <div className="space-y-3 text-sm flex-1 min-w-[180px]">
              <label className="block">Linear speed: {speed.toFixed(2)} m/s
                <input type="range" min={0.05} max={0.5} step={0.05} value={speed}
                  onChange={(e) => setSpeed(+e.target.value)} className="w-full" /></label>
              <label className="block">Turn rate: {turn.toFixed(1)} rad/s
                <input type="range" min={0.2} max={1.5} step={0.1} value={turn}
                  onChange={(e) => setTurn(+e.target.value)} className="w-full" /></label>
              <div className="text-slate-400">
                measured: {s?.telemetry ? `${s.telemetry.linear.toFixed(2)} m/s, ${s.telemetry.angular.toFixed(2)} rad/s` : '—'}
              </div>
            </div>
          </div>
        </div>
        <div className="card">
          <div className="label mb-2">Follow a colour target (autonomy)</div>
          <div className="flex flex-wrap gap-2">
            {COLORS.map((c) => (
              <button key={c} className={`px-3 py-1.5 rounded-lg text-sm text-white ${SWATCH[c]}`}
                onClick={() => act(api.follow(c), '')}>{c}</button>
            ))}
            <button className="btn" onClick={() => act(api.follow('stop'), '')}>stop following</button>
          </div>
          <p className="text-xs text-slate-400 mt-2">Autonomy state: {s?.autonomy_state ?? '—'}</p>
        </div>
      </div>
      <div className="card">
        <div className="label mb-2">Camera (perception debug image, ~3 Hz)</div>
        {cam ? (
          <img src={cam} alt="robot camera" className="w-full rounded-lg [image-rendering:pixelated]" />
        ) : (
          <div className="aspect-[4/3] flex items-center justify-center text-slate-500 bg-slate-950 rounded-lg text-sm text-center p-4">
            No camera image (camera disabled, perception not running, or no frames yet)
          </div>
        )}
        <div className="mt-3 text-sm">
          <div className="label mb-1">Detections {s?.perception_ms !== undefined && `(${s.perception_ms.toFixed(1)} ms/frame)`}</div>
          {s?.objects.length ? s.objects.map((o) => (
            <div key={`${o.class}-${o.track_id}`} className="text-slate-300">
              {o.class} #{o.track_id} · bearing {(o.bearing * 180 / Math.PI).toFixed(0)}° ·{' '}
              {o.distance !== null ? `${o.distance.toFixed(2)} m` : 'distance n/a'} · {o.detector}
            </div>
          )) : <div className="text-slate-500">none</div>}
        </div>
      </div>
    </div>
  );
}
