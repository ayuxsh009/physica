import { useCallback, useEffect, useRef, useState } from 'react';
import { Crosshair, Play, Trash2, X } from 'lucide-react';
import { api, getJson } from '../api';
import { useAction } from '../components/Toast';
import type { MapData, RobotState } from '../types';

interface View { scale: number; cx: number; cy: number } // px per metre, world point at canvas centre

function decodeMap(m: MapData): HTMLCanvasElement {
  const bin = atob(m.data);
  const c = document.createElement('canvas');
  c.width = m.width;
  c.height = m.height;
  const ctx = c.getContext('2d')!;
  const img = ctx.createImageData(m.width, m.height);
  for (let row = 0; row < m.height; row++) {
    // data row 0 = min y; canvas row 0 = top = max y
    const dst = (m.height - 1 - row) * m.width;
    for (let col = 0; col < m.width; col++) {
      const v = bin.charCodeAt(row * m.width + col);
      const rgb = v === 1 ? [203, 213, 225] : v === 255 ? [51, 65, 85] : [15, 23, 42];
      const i = (dst + col) * 4;
      img.data[i] = rgb[0]; img.data[i + 1] = rgb[1]; img.data[i + 2] = rgb[2]; img.data[i + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  return c;
}

export default function Environment({ state: s }: { state: RobotState | null }) {
  const act = useAction();
  const canvas = useRef<HTMLCanvasElement>(null);
  const wrap = useRef<HTMLDivElement>(null);
  const [map, setMap] = useState<MapData | null>(null);
  const mapImg = useRef<HTMLCanvasElement | null>(null);
  const [view, setView] = useState<View | null>(null);
  const [waypoints, setWaypoints] = useState<{ x: number; y: number }[]>([]);
  const [goal, setGoal] = useState<{ x: number; y: number } | null>(null);
  const [loop, setLoop] = useState(false);
  const [hover, setHover] = useState<{ x: number; y: number } | null>(null);
  const drag = useRef<{ x: number; y: number; moved: boolean; view: View } | null>(null);
  const [size, setSize] = useState({ w: 800, h: 560 });

  const mapVersion = s?.map_version ?? 0;
  useEffect(() => {
    getJson('/api/map').then((m: MapData) => {
      mapImg.current = decodeMap(m);
      setMap(m);
    }).catch(() => setMap(null));
  }, [mapVersion]);

  // Fit view to the map once it arrives.
  useEffect(() => {
    if (!map) return;
    const wm = map.width * map.resolution, hm = map.height * map.resolution;
    setView({ scale: Math.min(size.w / wm, size.h / hm) * 0.95,
      cx: map.origin[0] + wm / 2, cy: map.origin[1] + hm / 2 });
  }, [map, size.w, size.h]);

  useEffect(() => {
    const el = wrap.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setSize({ w: el.clientWidth, h: Math.max(360, Math.min(700, el.clientWidth * 0.7)) }));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const v: View = view ?? { scale: 40, cx: s?.telemetry?.x ?? 0, cy: s?.telemetry?.y ?? 0 };
  const toCanvas = useCallback((x: number, y: number): [number, number] =>
    [size.w / 2 + (x - v.cx) * v.scale, size.h / 2 - (y - v.cy) * v.scale], [v.cx, v.cy, v.scale, size]);
  const toWorld = (px: number, py: number) => ({ x: v.cx + (px - size.w / 2) / v.scale, y: v.cy - (py - size.h / 2) / v.scale });

  // Draw.
  useEffect(() => {
    const c = canvas.current;
    if (!c) return;
    const ctx = c.getContext('2d')!;
    ctx.fillStyle = '#020617';
    ctx.fillRect(0, 0, c.width, c.height);
    if (map && mapImg.current) {
      const [x0, y1] = toCanvas(map.origin[0], map.origin[1] + map.height * map.resolution);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(mapImg.current, x0, y1, map.width * map.resolution * v.scale, map.height * map.resolution * v.scale);
    }
    // 1 m grid
    ctx.strokeStyle = 'rgba(148,163,184,0.08)';
    const tl = toWorld(0, 0), br = toWorld(size.w, size.h);
    for (let x = Math.floor(tl.x); x <= br.x; x++) { const [px] = toCanvas(x, 0); ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, size.h); ctx.stroke(); }
    for (let y = Math.floor(br.y); y <= tl.y; y++) { const [, py] = toCanvas(0, y); ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(size.w, py); ctx.stroke(); }
    if (!s) return;
    // scan
    ctx.fillStyle = '#f43f5e';
    for (const [x, y] of s.scan_points) { const [px, py] = toCanvas(x, y); ctx.fillRect(px - 1, py - 1, 2, 2); }
    // path
    if (s.path.length) {
      ctx.strokeStyle = '#22d3ee'; ctx.lineWidth = 2; ctx.beginPath();
      const start = s.path[0];  // the plan as computed (first point = robot position at planning time)
      ctx.moveTo(...toCanvas(start[0], start[1]));
      for (const [x, y] of s.path) ctx.lineTo(...toCanvas(x, y));
      ctx.stroke(); ctx.lineWidth = 1;
    }
    // mission waypoints
    waypoints.forEach((w, i) => {
      const [px, py] = toCanvas(w.x, w.y);
      ctx.fillStyle = '#a78bfa'; ctx.beginPath(); ctx.arc(px, py, 6, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = '#0f172a'; ctx.font = 'bold 9px sans-serif'; ctx.textAlign = 'center'; ctx.fillText(String(i + 1), px, py + 3);
    });
    if (goal) {
      const [px, py] = toCanvas(goal.x, goal.y);
      ctx.strokeStyle = '#facc15'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(px - 7, py - 7); ctx.lineTo(px + 7, py + 7); ctx.moveTo(px + 7, py - 7); ctx.lineTo(px - 7, py + 7); ctx.stroke();
      ctx.lineWidth = 1;
    }
    const robot = (x: number, y: number, th: number, fill: string, stroke: string) => {
      const [px, py] = toCanvas(x, y);
      const r = Math.max(8, 0.25 * v.scale);
      ctx.save(); ctx.translate(px, py); ctx.rotate(-th);
      ctx.beginPath(); ctx.moveTo(r, 0); ctx.lineTo(-r * 0.7, r * 0.6); ctx.lineTo(-r * 0.7, -r * 0.6); ctx.closePath();
      ctx.fillStyle = fill; ctx.strokeStyle = stroke; ctx.fill(); ctx.stroke(); ctx.restore();
    };
    if (s.ground_truth) {
      const g = s.ground_truth;
      robot(g.x, g.y, g.theta, 'rgba(250,204,21,0.15)', 'rgba(250,204,21,0.7)');
      const [px, py] = toCanvas(g.x, g.y);
      ctx.fillStyle = 'rgba(250,204,21,0.8)'; ctx.font = '10px sans-serif'; ctx.textAlign = 'left';
      ctx.fillText('ground truth', px + 12, py + 14);
    }
    if (s.telemetry) robot(s.telemetry.x, s.telemetry.y, s.telemetry.theta, '#38bdf8', '#e0f2fe');
    // detections (bearing/distance relative to the robot)
    if (s.telemetry) {
      for (const o of s.objects) {
        if (o.distance === null) continue;
        const a = s.telemetry.theta + o.bearing;
        const [px, py] = toCanvas(s.telemetry.x + (o.distance + 0.1) * Math.cos(a), s.telemetry.y + (o.distance + 0.1) * Math.sin(a));
        ctx.strokeStyle = o.class === 'red' ? '#ef4444' : o.class === 'green' ? '#22c55e' : o.class === 'blue' ? '#3b82f6' : '#eab308';
        ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(px, py, 8, 0, Math.PI * 2); ctx.stroke(); ctx.lineWidth = 1;
      }
    }
  });

  const pos = (e: React.PointerEvent | React.WheelEvent) => {
    const r = canvas.current!.getBoundingClientRect();
    return { px: (e.clientX - r.left) * (size.w / r.width), py: (e.clientY - r.top) * (size.h / r.height) };
  };

  return (
    <div className="grid gap-4 xl:grid-cols-[1fr_320px]">
      <div className="card" ref={wrap}>
        <canvas ref={canvas} width={size.w} height={size.h} className="w-full rounded-lg cursor-crosshair touch-none"
          onPointerDown={(e) => { const p = pos(e); drag.current = { x: p.px, y: p.py, moved: false, view: v }; }}
          onPointerMove={(e) => {
            const p = pos(e);
            setHover(toWorld(p.px, p.py));
            const d = drag.current;
            if (d && (e.buttons & 1)) {
              const dx = p.px - d.x, dy = p.py - d.y;
              if (Math.hypot(dx, dy) > 4) d.moved = true;
              if (d.moved) setView({ ...d.view, cx: d.view.cx - dx / d.view.scale, cy: d.view.cy + dy / d.view.scale });
            }
          }}
          onPointerUp={async (e) => {
            const d = drag.current;
            drag.current = null;
            if (!d || d.moved) return;
            const w = toWorld(pos(e).px, pos(e).py);
            const pt = { x: +w.x.toFixed(2), y: +w.y.toFixed(2) };
            if (e.shiftKey) { setWaypoints((ws) => [...ws, pt]); return; }
            setGoal(pt);
            await act(api.navigate(pt.x, pt.y), `navigating to (${pt.x}, ${pt.y})`);
          }}
          onPointerLeave={() => setHover(null)}
          onWheel={(e) => {
            const p = pos(e);
            const before = toWorld(p.px, p.py);
            const scale = Math.min(400, Math.max(5, v.scale * (e.deltaY < 0 ? 1.15 : 1 / 1.15)));
            // keep the point under the cursor fixed
            setView({ scale, cx: before.x - (p.px - size.w / 2) / scale, cy: before.y + (p.py - size.h / 2) / scale });
          }}
        />
        <div className="flex justify-between text-xs text-slate-500 mt-2">
          <span>click: navigate · shift-click: add waypoint · drag: pan · wheel: zoom</span>
          <span>{hover ? `x ${hover.x.toFixed(2)}  y ${hover.y.toFixed(2)}` : ''}</span>
        </div>
      </div>
      <div className="space-y-4">
        <div className="card space-y-2 text-sm">
          <div className="label">Navigation</div>
          <div>State: <span className="text-sky-300">{s?.autonomy_state ?? '—'}</span></div>
          <div>{s?.navigation.active ? s.navigation.goal : 'no active goal'}</div>
          {s?.navigation.feedback && (
            <div className="text-xs text-slate-400">
              {Object.entries(s.navigation.feedback).map(([k, val]) => (
                <div key={k}>{k}: {typeof val === 'number' ? val.toFixed(2) : String(val)}</div>
              ))}
            </div>
          )}
          {s?.navigation.result && (
            <div className={`text-xs ${s.navigation.result.success ? 'text-emerald-400' : 'text-red-400'}`}>
              last result: {s.navigation.result.reason}
            </div>
          )}
          <button className="btn flex items-center gap-1" onClick={() => { setGoal(null); act(api.cancel(), ''); }}>
            <X size={14} /> Cancel / stop
          </button>
        </div>
        <div className="card space-y-2 text-sm">
          <div className="label">Mission ({waypoints.length} waypoints)</div>
          {waypoints.map((w, i) => <div key={i} className="text-xs text-slate-400">{i + 1}. ({w.x}, {w.y})</div>)}
          <label className="flex items-center gap-2 text-xs"><input type="checkbox" checked={loop} onChange={(e) => setLoop(e.target.checked)} /> loop</label>
          <div className="flex gap-2">
            <button className="btn-primary flex items-center gap-1" disabled={!waypoints.length}
              onClick={() => act(api.mission(waypoints, loop), 'mission started')}><Play size={14} /> Run</button>
            <button className="btn flex items-center gap-1" onClick={() => setWaypoints([])}><Trash2 size={14} /> Clear</button>
            <button className="btn flex items-center gap-1" onClick={() => setView(null)} title="reset view"><Crosshair size={14} /></button>
          </div>
        </div>
        <div className="card text-sm space-y-1">
          <div className="label">Legend</div>
          <div><span className="text-sky-400">▲</span> robot (odometry) · <span className="text-yellow-400">△</span> ground truth (simulator)</div>
          <div><span className="text-cyan-400">—</span> planned path · <span className="text-rose-500">·</span> LiDAR · <span className="text-violet-400">●</span> waypoints</div>
          <div className="label pt-2">Obstacle sectors (m)</div>
          {s?.obstacles ? (
            <div className="text-xs text-slate-400">front {s.obstacles.front.toFixed(2)} · left {s.obstacles.left.toFixed(2)} ·
              right {s.obstacles.right.toFixed(2)} · rear {s.obstacles.rear.toFixed(2)}</div>
          ) : <div className="text-xs text-slate-500">no LiDAR summary</div>}
          <div className="label pt-2">Detected objects</div>
          {s?.objects.length ? s.objects.map((o) => (
            <div key={`${o.class}-${o.track_id}`} className="text-xs">{o.class} #{o.track_id} — {o.distance !== null ? `${o.distance.toFixed(2)} m` : 'n/a'}</div>
          )) : <div className="text-xs text-slate-500">none</div>}
        </div>
      </div>
    </div>
  );
}
