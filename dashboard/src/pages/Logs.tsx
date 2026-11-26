import { useEffect, useRef, useState } from 'react';
import { getJson } from '../api';
import type { LogEntry } from '../types';

const LEVELS = ['ALL', 'DEBUG', 'INFO', 'WARN', 'ERROR', 'FATAL'];
const COLOR: Record<string, string> = { DEBUG: 'text-slate-500', INFO: 'text-slate-300', WARN: 'text-amber-400', ERROR: 'text-red-400', FATAL: 'text-fuchsia-400' };

export default function Logs({ onLog }: { onLog: (f: (e: LogEntry) => void) => () => void }) {
  const [logs, setLogs] = useState<LogEntry[]>([]);
  const [level, setLevel] = useState('ALL');
  const [text, setText] = useState('');
  const [follow, setFollow] = useState(true);
  const box = useRef<HTMLDivElement>(null);

  useEffect(() => {
    getJson('/api/logs?limit=500').then((l: LogEntry[]) => setLogs(l)).catch(() => {});
    return onLog((e) => setLogs((l) => [...l.slice(-999), e]));
  }, [onLog]);

  const shown = logs.filter((e) => (level === 'ALL' || e.level === level) &&
    (!text || `${e.node} ${e.msg}`.toLowerCase().includes(text.toLowerCase())));

  useEffect(() => {
    if (follow && box.current) box.current.scrollTop = box.current.scrollHeight;
  }, [shown.length, follow]);

  return (
    <div className="card space-y-3">
      <div className="flex flex-wrap gap-2 items-center">
        {LEVELS.map((l) => (
          <button key={l} onClick={() => setLevel(l)} className={level === l ? 'btn-primary' : 'btn'}>{l}</button>
        ))}
        <input value={text} onChange={(e) => setText(e.target.value)} placeholder="filter text / node"
          className="bg-slate-950 border border-slate-700 rounded-lg px-3 py-1.5 text-sm w-56" />
        <label className="flex items-center gap-1 text-sm ml-auto">
          <input type="checkbox" checked={follow} onChange={(e) => setFollow(e.target.checked)} /> auto-scroll
        </label>
        <button className="btn" onClick={() => setLogs([])}>clear view</button>
      </div>
      <div ref={box} className="h-[65vh] overflow-auto font-mono text-xs bg-slate-950 rounded-lg p-2">
        {shown.length === 0 && <div className="text-slate-500">no log entries</div>}
        {shown.map((e, i) => (
          <div key={i} className={COLOR[e.level] ?? ''}>
            <span className="text-slate-600">{new Date(e.t * 1000).toLocaleTimeString()}</span>{' '}
            <span className="w-12 inline-block">{e.level}</span>{' '}
            <span className="text-sky-500">[{e.node}]</span> {e.msg}
          </div>
        ))}
      </div>
      <div className="text-xs text-slate-500">{shown.length} / {logs.length} entries (from /rosout)</div>
    </div>
  );
}
