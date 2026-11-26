import { useState } from 'react';
import { Activity, Bot, Gamepad2, Map, Network, ScrollText } from 'lucide-react';
import { useRobot } from './useRobot';
import { ToastProvider } from './components/Toast';
import { EstopButton } from './components/EstopControls';
import Overview from './pages/Overview';
import Control from './pages/Control';
import Environment from './pages/Environment';
import Performance from './pages/Performance';
import Logs from './pages/Logs';
import Architecture from './pages/Architecture';
import { MODE_NAMES, SAFETY_COLORS, SAFETY_NAMES } from './types';

const TABS = [
  { id: 'overview', label: 'Overview', icon: Bot },
  { id: 'control', label: 'Robot Control', icon: Gamepad2 },
  { id: 'env', label: 'Live Environment', icon: Map },
  { id: 'perf', label: 'Performance', icon: Activity },
  { id: 'logs', label: 'Logs', icon: ScrollText },
  { id: 'arch', label: 'Architecture', icon: Network },
] as const;
type TabId = (typeof TABS)[number]['id'];

export default function App() {
  const robot = useRobot();
  // Tab is mirrored in the URL hash (#env, #perf, ...) so pages are bookmarkable.
  const fromHash = (): TabId => {
    const h = window.location.hash.replace('#', '');
    return (TABS.find((t) => t.id === h)?.id ?? 'overview') as TabId;
  };
  const [tab, setTabState] = useState<TabId>(fromHash);
  const setTab = (id: TabId) => {
    setTabState(id);
    window.history.replaceState(null, '', `#${id}`);
  };
  const s = robot.state;
  const stale = s ? !s.last_update || Date.now() / 1000 - s.last_update > 3 : true;
  const level = s?.safety?.level ?? -1;

  return (
    <ToastProvider>
      <div className="min-h-screen flex flex-col">
        <header className="flex flex-wrap items-center gap-3 px-4 py-3 border-b border-slate-800 bg-slate-900/80 sticky top-0 z-40 backdrop-blur">
          <div className="font-bold text-lg text-sky-400 mr-2">Physica Control Center</div>
          <span className={`text-xs px-2 py-0.5 rounded-full ${robot.connected ? 'bg-emerald-700' : 'bg-red-700'}`}>
            {robot.connected ? 'backend connected' : 'backend disconnected'}
          </span>
          {s && (
            <>
              <span className="text-xs px-2 py-0.5 rounded-full bg-slate-700">
                mode {MODE_NAMES[s.telemetry?.mode ?? 0]}
              </span>
              <span className={`text-xs px-2 py-0.5 rounded-full ${level >= 0 ? SAFETY_COLORS[level] : 'bg-slate-700'}`}>
                safety {level >= 0 ? SAFETY_NAMES[level] : '?'}
              </span>
            </>
          )}
          <div className="ml-auto"><EstopButton /></div>
        </header>
        {!robot.connected && (
          <div className="bg-red-800 text-center text-sm py-1">Disconnected from backend — reconnecting…</div>
        )}
        {robot.connected && robot.bridge === 'fake' && (
          <div className="bg-amber-700 text-center text-sm py-1">
            FAKE BRIDGE: toy kinematics, no ROS. Data on this page is not from the robot.
          </div>
        )}
        {robot.connected && robot.bridge !== 'fake' && stale && (
          <div className="bg-amber-800 text-center text-sm py-1">No telemetry from the robot (is the ROS stack running?)</div>
        )}
        <nav className="flex flex-wrap gap-1 px-4 pt-3">
          {TABS.map(({ id, label, icon: Icon }) => (
            <button key={id} onClick={() => setTab(id)}
              className={`flex items-center gap-1.5 px-3 py-2 rounded-t-lg text-sm ${tab === id ? 'bg-slate-800 text-sky-300' : 'text-slate-400 hover:text-slate-200'}`}>
              <Icon size={16} /> {label}
            </button>
          ))}
        </nav>
        <main className="flex-1 p-4 border-t border-slate-800">
          {tab === 'overview' && <Overview state={s} bridge={robot.bridge} />}
          {tab === 'control' && <Control state={s} />}
          {tab === 'env' && <Environment state={s} />}
          {tab === 'perf' && <Performance />}
          {tab === 'logs' && <Logs onLog={robot.onLog} />}
          {tab === 'arch' && <Architecture />}
        </main>
      </div>
    </ToastProvider>
  );
}
