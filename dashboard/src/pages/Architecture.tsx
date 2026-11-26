interface Box { id: string; x: number; y: number; w: number; label: string; sub: string; color: string }

const BOXES: Box[] = [
  { id: 'manual', x: 20, y: 30, w: 170, label: 'Dashboard / backend', sub: 'manual RobotCommand', color: '#0ea5e9' },
  { id: 'auto', x: 20, y: 130, w: 170, label: 'autonomy_node (Py)', sub: 'FSM · A* · FollowPath', color: '#a855f7' },
  { id: 'ext', x: 20, y: 230, w: 170, label: 'network_gateway (C++)', sub: 'TCP 7400 / UDP telemetry', color: '#f59e0b' },
  { id: 'mc', x: 260, y: 130, w: 180, label: 'motion_controller (C++)', sub: 'mode arbitration · PID · 50 Hz', color: '#22c55e' },
  { id: 'safety', x: 500, y: 130, w: 180, label: 'safety_controller (C++)', sub: 'e-stop · limits · collision gate', color: '#ef4444' },
  { id: 'drv', x: 740, y: 130, w: 170, label: 'diff_drive_driver (C++)', sub: 'kinematics · odometry', color: '#14b8a6' },
  { id: 'gz', x: 740, y: 280, w: 170, label: 'Gazebo Harmonic', sub: 'ros2_control · sensors', color: '#64748b' },
  { id: 'per', x: 500, y: 330, w: 180, label: 'perception (Py)', sub: 'colour CV · ONNX · LiDAR', color: '#ec4899' },
  { id: 'sdk', x: 20, y: 330, w: 170, label: 'Python SDK client', sub: 'no ROS needed', color: '#f59e0b' },
];
const ARROWS: [string, string, string][] = [
  ['manual', 'mc', '/physica/cmd/manual'], ['auto', 'mc', 'cmd/autonomy + FollowPath'], ['ext', 'mc', '/physica/cmd/external'],
  ['mc', 'safety', 'cmd_vel/request'], ['safety', 'drv', 'cmd_vel/safe'], ['drv', 'gz', 'wheel velocities'],
  ['gz', 'per', 'camera · /scan'], ['per', 'auto', 'objects'], ['sdk', 'ext', 'PHY1 frames'],
];

export default function Architecture() {
  const byId = Object.fromEntries(BOXES.map((b) => [b.id, b]));
  const H = 50;
  const center = (b: Box) => [b.x + b.w / 2, b.y + H / 2];
  return (
    <div className="space-y-4">
      <div className="card overflow-x-auto">
        <svg viewBox="0 0 930 410" className="min-w-[760px] w-full">
          <defs>
            <marker id="arr" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
              <path d="M0,0 L10,5 L0,10 z" fill="#94a3b8" />
            </marker>
          </defs>
          {ARROWS.map(([a, b, label]) => {
            const [x1, y1] = center(byId[a]);
            const [x2, y2] = center(byId[b]);
            // clip line to box edges (approx: shorten by half-width/height)
            const dx = x2 - x1, dy = y2 - y1, len = Math.hypot(dx, dy);
            const k1 = Math.min(byId[a].w / 2 / Math.abs(dx || 1e-9), H / 2 / Math.abs(dy || 1e-9));
            const k2 = Math.min(byId[b].w / 2 / Math.abs(dx || 1e-9), H / 2 / Math.abs(dy || 1e-9));
            const sx = x1 + dx * k1, sy = y1 + dy * k1, ex = x2 - dx * k2, ey = y2 - dy * k2;
            return (
              <g key={a + b}>
                <line x1={sx} y1={sy} x2={ex} y2={ey} stroke="#94a3b8" strokeWidth="1.5" markerEnd="url(#arr)" />
                {len > 0 && <text x={(sx + ex) / 2} y={(sy + ey) / 2 - 5} fill="#cbd5e1" fontSize="10" textAnchor="middle">{label}</text>}
              </g>
            );
          })}
          {BOXES.map((b) => (
            <g key={b.id}>
              <rect x={b.x} y={b.y} width={b.w} height={H} rx="10" fill="#0f172a" stroke={b.color} strokeWidth="2" />
              <text x={b.x + b.w / 2} y={b.y + 21} fill="#f1f5f9" fontSize="12" fontWeight="600" textAnchor="middle">{b.label}</text>
              <text x={b.x + b.w / 2} y={b.y + 38} fill="#94a3b8" fontSize="10" textAnchor="middle">{b.sub}</text>
            </g>
          ))}
        </svg>
      </div>
      <div className="grid gap-4 md:grid-cols-3 text-sm text-slate-300">
        <div className="card"><div className="label mb-1">One path to the wheels</div>
          Every command source goes through motion_controller arbitration and then safety_controller. diff_drive_driver listens
          only to <code>/physica/cmd_vel/safe</code>, so nothing bypasses the e-stop, limits or collision gate.</div>
        <div className="card"><div className="label mb-1">Mode arbitration</div>
          IDLE / MANUAL / AUTONOMOUS / EXTERNAL. Only the source that matches the active mode is accepted; commands expire
          after their TTL, so a silent sender stops the robot.</div>
        <div className="card"><div className="label mb-1">This dashboard</div>
          FastAPI runs rclpy in a background thread and streams state over a WebSocket at 10 Hz. Commands use REST.
          No authentication: keep it on localhost.</div>
      </div>
    </div>
  );
}
