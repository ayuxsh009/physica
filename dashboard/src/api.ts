export class ApiError extends Error {}

async function handle(r: Response) {
  if (!r.ok) {
    let detail = `${r.status} ${r.statusText}`;
    try {
      const j = await r.json();
      if (j.detail) detail = typeof j.detail === 'string' ? j.detail : JSON.stringify(j.detail);
    } catch { /* not json */ }
    throw new ApiError(detail);
  }
  return r.json();
}

export const getJson = (path: string) => fetch(path).then(handle);
export const post = (path: string, body: unknown = {}) =>
  fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }).then(handle);

export const api = {
  mode: (mode: number) => post('/api/mode', { mode }),
  cmd: (linear: number, angular: number) => post('/api/cmd', { linear, angular }),
  estop: (reason = 'dashboard') => post('/api/estop', { reason }),
  reset: (confirmation: string) => post('/api/reset', { confirmation }),
  navigate: (x: number, y: number, tolerance = 0.25) => post('/api/navigate', { x, y, tolerance }),
  mission: (waypoints: { x: number; y: number }[], loop = false) => post('/api/mission', { waypoints, loop }),
  cancel: () => post('/api/cancel'),
  follow: (target: string) => post('/api/follow', { target }),
};
