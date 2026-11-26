import type { ReactNode } from 'react';
import { EstopButton, ResetPanel } from '../components/EstopControls';
import { MODE_NAMES, SAFETY_COLORS, SAFETY_NAMES, type RobotState } from '../types';

const f = (v: number | undefined | null, d = 2) => (v === undefined || v === null || !isFinite(v) ? '—' : v.toFixed(d));

function Stat({ label, children }: { label: string; children: ReactNode }) {
  return (
    <div className="card">
      <div className="label mb-1">{label}</div>
      <div className="text-xl font-semibold">{children}</div>
    </div>
  );
}

export default function Overview({ state: s, bridge }: { state: RobotState | null; bridge: string }) {
  if (!s) return <div className="text-slate-400">Waiting for data…</div>;
  const t = s.telemetry;
  const sf = s.safety;
  const level = sf?.level ?? 0;
  return (
    <div className="grid gap-4 lg:grid-cols-3">
      <div className="lg:col-span-2 grid gap-4 sm:grid-cols-2 xl:grid-cols-3 content-start">
        <Stat label="Bridge">
          <span className={bridge === 'fake' ? 'text-amber-400' : 'text-emerald-400'}>{bridge}</span>
          <span className="text-sm text-slate-400 ml-2">{s.connected ? 'robot data received' : 'no robot data'}</span>
        </Stat>
        <Stat label="Control mode">{MODE_NAMES[t?.mode ?? 0]}</Stat>
        <Stat label="Autonomy state">{s.autonomy_state}</Stat>
        <Stat label="Safety level">
          <span className={`px-2 py-0.5 rounded ${SAFETY_COLORS[level]}`}>{SAFETY_NAMES[level]}</span>
          <div className="text-xs text-slate-400 mt-2 font-normal">
            {sf?.violations.length ? sf.violations.join(', ') : 'no active violations'}
          </div>
        </Stat>
        <Stat label="Pose (odometry)">
          x {f(t?.x)} · y {f(t?.y)} · θ {f(t?.theta)}
          {s.ground_truth && (
            <div className="text-xs text-slate-500 font-normal mt-1">
              ground truth: {f(s.ground_truth.x)}, {f(s.ground_truth.y)} (error{' '}
              {t ? f(Math.hypot(t.x - s.ground_truth.x, t.y - s.ground_truth.y), 3) : '—'} m)
            </div>
          )}
        </Stat>
        <Stat label="Velocity">{f(t?.linear)} m/s · {f(t?.angular)} rad/s</Stat>
        <Stat label="Closest obstacle">{sf && sf.min_obstacle >= 0 ? `${f(sf.min_obstacle)} m` : '—'}</Stat>
        <Stat label="Navigation">
          <span className="text-base">{s.navigation.active ? s.navigation.goal : 'idle'}</span>
          {s.navigation.result && (
            <div className={`text-xs font-normal mt-1 ${s.navigation.result.success ? 'text-emerald-400' : 'text-red-400'}`}>
              last: {s.navigation.result.success ? 'success' : 'failed'} — {s.navigation.result.reason}
            </div>
          )}
        </Stat>
        <Stat label="Detections">{s.objects.length} object(s)</Stat>
      </div>
      <div className="space-y-4">
        <EstopButton big />
        <ResetPanel latched={!!sf?.estop} />
        <div className="card text-sm text-slate-400">
          The E-STOP latches in the safety controller: every motion source is blocked until it is reset.
          Telemetry sequence: {t?.sequence ?? '—'}.
        </div>
      </div>
    </div>
  );
}
