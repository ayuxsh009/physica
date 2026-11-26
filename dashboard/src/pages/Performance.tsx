import { useState } from 'react';
import { CartesianGrid, Legend, Line, LineChart, ResponsiveContainer, Tooltip, XAxis, YAxis } from 'recharts';
import { getJson } from '../api';
import { useInterval } from '../useRobot';
import type { MetricSample } from '../types';

type History = Record<string, MetricSample[]>;
const PALETTE = ['#38bdf8', '#f472b6', '#a3e635', '#fbbf24', '#c084fc', '#2dd4bf', '#fb7185', '#94a3b8', '#facc15', '#60a5fa', '#4ade80'];

/** Merge per-series samples into rows keyed by relative time (s). */
function merge(series: Record<string, MetricSample[]>, key: keyof MetricSample) {
  const all = Object.values(series).flat();
  if (!all.length) return [];
  const t0 = Math.max(...all.map((s) => s.t ?? 0));
  const rows = new Map<number, Record<string, number>>();
  for (const [name, samples] of Object.entries(series)) {
    for (const s of samples) {
      const v = s[key];
      if (v === undefined || s.t === undefined) continue;
      const t = Math.round(s.t - t0);
      const row = rows.get(t) ?? { t };
      row[name] = +Number(v).toFixed(4);
      rows.set(t, row);
    }
  }
  return [...rows.values()].sort((a, b) => a.t - b.t);
}

function Chart({ title, data, names, unit }: { title: string; data: Record<string, number>[]; names: string[]; unit: string }) {
  return (
    <div className="card">
      <div className="label mb-2">{title}</div>
      {data.length === 0 ? <div className="text-slate-500 text-sm h-48 flex items-center justify-center">no data yet</div> : (
        <ResponsiveContainer width="100%" height={220}>
          <LineChart data={data} margin={{ top: 5, right: 10, left: 0, bottom: 0 }}>
            <CartesianGrid stroke="#1e293b" />
            <XAxis dataKey="t" stroke="#64748b" fontSize={11} unit="s" />
            <YAxis stroke="#64748b" fontSize={11} unit={unit} width={60} />
            <Tooltip contentStyle={{ background: '#0f172a', border: '1px solid #334155' }} />
            <Legend wrapperStyle={{ fontSize: 11 }} />
            {names.map((n, i) => (
              <Line key={n} type="monotone" dataKey={n} stroke={PALETTE[i % PALETTE.length]} dot={false} isAnimationActive={false} connectNulls />
            ))}
          </LineChart>
        </ResponsiveContainer>
      )}
    </div>
  );
}

export default function Performance() {
  const [hist, setHist] = useState<History>({});
  const [err, setErr] = useState<string | null>(null);
  useInterval(() => {
    getJson('/api/metrics/history').then((h: History) => { setHist(h); setErr(null); }).catch((e) => setErr(String(e)));
  }, 2000);

  const nodes = Object.fromEntries(Object.entries(hist).filter(([k]) => !k.startsWith('proc:')));
  const procs = Object.fromEntries(Object.entries(hist).filter(([k]) => k.startsWith('proc:')).map(([k, v]) => [k.slice(5), v]));
  const mc: History = nodes['motion_controller'] ? { motion_controller: nodes['motion_controller'] } : {};
  const latest = nodes['motion_controller']?.at(-1);

  return (
    <div className="space-y-4">
      {err && <div className="text-red-400 text-sm">{err}</div>}
      {latest && (
        <div className="grid gap-4 sm:grid-cols-2 lg:grid-cols-5">
          {[
            ['loop frequency', `${latest.loop_hz?.toFixed(2)} Hz`],
            ['loop jitter (mean)', `${latest.loop_jitter_ms?.toFixed(3)} ms`],
            ['loop exec time', `${latest.loop_exec_ms?.toFixed(3)} ms`],
            ['command latency p99', latest.command_latency_ms_p99 ? `${latest.command_latency_ms_p99.toFixed(3)} ms` : '— (no commands yet)'],
            ['dropped commands', String(latest.dropped ?? 0)],
          ].map(([l, v]) => (
            <div key={l} className="card"><div className="label">{l}</div><div className="text-xl font-semibold">{v}</div></div>
          ))}
        </div>
      )}
      <div className="grid gap-4 xl:grid-cols-2">
        <Chart title="Control loop jitter (motion_controller, mean |period − nominal|)" unit="ms"
          data={merge(mc, 'loop_jitter_ms')} names={Object.keys(mc)} />
        <Chart title="Control loop frequency" unit="Hz" data={merge(mc, 'loop_hz')} names={Object.keys(mc)} />
        <Chart title="Command latency mean (publisher → motion_controller)" unit="ms"
          data={merge(mc, 'command_latency_ms_mean')} names={Object.keys(mc)} />
        <Chart title="Command latency p99" unit="ms" data={merge(mc, 'command_latency_ms_p99')} names={Object.keys(mc)} />
        <Chart title="CPU per process (% of one core)" unit="%" data={merge(procs, 'cpu_percent')} names={Object.keys(procs)} />
        <Chart title="Memory per process (RSS)" unit="MB" data={merge(procs, 'memory_mb')} names={Object.keys(procs)} />
      </div>
      <p className="text-xs text-slate-500">
        Per-process data comes from metrics_collector (/proc sampling, 1 Hz); loop and latency data from motion_controller's
        own PerformanceMetrics. Last 120 samples per series.
      </p>
    </div>
  );
}
