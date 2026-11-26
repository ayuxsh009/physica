import { useState } from 'react';
import { OctagonX, RotateCcw } from 'lucide-react';
import { api } from '../api';
import { useAction } from './Toast';

export function EstopButton({ big = false }: { big?: boolean }) {
  const act = useAction();
  return (
    <button
      onClick={() => act(api.estop('dashboard button'), 'EMERGENCY STOP latched')}
      className={`flex items-center justify-center gap-2 rounded-xl bg-red-600 hover:bg-red-500 active:bg-red-700 font-bold text-white shadow-lg ring-2 ring-red-400 ${big ? 'w-full py-6 text-2xl' : 'px-4 py-2'}`}
      title="Emergency stop (latched until reset)"
    >
      <OctagonX size={big ? 32 : 18} /> E-STOP
    </button>
  );
}

export function ResetPanel({ latched }: { latched: boolean }) {
  const [text, setText] = useState('');
  const act = useAction();
  if (!latched) return null;
  return (
    <div className="card border-red-700 bg-red-950/40 space-y-2">
      <div className="font-semibold text-red-300">Emergency stop is latched</div>
      <p className="text-sm text-slate-400">
        Make sure the robot's surroundings are safe, then type <code className="text-red-300">RESET</code> to clear it.
        The robot comes back in IDLE mode.
      </p>
      <div className="flex gap-2">
        <input value={text} onChange={(e) => setText(e.target.value)} placeholder="type RESET"
          className="bg-slate-950 border border-slate-700 rounded-lg px-3 py-1.5 text-sm w-40" />
        <button className="btn flex items-center gap-1" disabled={text !== 'RESET'}
          onClick={async () => { if (await act(api.reset(text), 'E-stop cleared')) setText(''); }}>
          <RotateCcw size={14} /> Reset
        </button>
      </div>
    </div>
  );
}
