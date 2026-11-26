import { useEffect, useRef, useState } from 'react';
import type { LogEntry, RobotState } from './types';

/** WebSocket connection to /ws with automatic reconnect. */
export function useRobot() {
  const [state, setState] = useState<RobotState | null>(null);
  const [connected, setConnected] = useState(false);
  const [bridge, setBridge] = useState<string>('?');
  const logListeners = useRef(new Set<(e: LogEntry) => void>());

  useEffect(() => {
    let ws: WebSocket | null = null;
    let timer: number | undefined;
    let closed = false;
    const connect = () => {
      const proto = location.protocol === 'https:' ? 'wss' : 'ws';
      ws = new WebSocket(`${proto}://${location.host}/ws`);
      ws.onopen = () => setConnected(true);
      ws.onmessage = (ev) => {
        const msg = JSON.parse(ev.data);
        if (msg.type === 'hello') setBridge(msg.data.bridge);
        else if (msg.type === 'state') {
          setState(msg.data);
          for (const e of msg.events ?? []) {
            if (e.type === 'log') logListeners.current.forEach((f) => f(e.data));
          }
        }
      };
      ws.onclose = () => {
        setConnected(false);
        if (!closed) timer = window.setTimeout(connect, 1500);
      };
      ws.onerror = () => ws?.close();
    };
    connect();
    return () => {
      closed = true;
      window.clearTimeout(timer);
      ws?.close();
    };
  }, []);

  const onLog = (f: (e: LogEntry) => void) => {
    logListeners.current.add(f);
    return () => { logListeners.current.delete(f); };
  };
  return { state, connected, bridge, onLog };
}

export function useInterval(fn: () => void, ms: number, enabled = true) {
  const ref = useRef(fn);
  ref.current = fn;
  useEffect(() => {
    if (!enabled) return;
    ref.current();
    const id = window.setInterval(() => ref.current(), ms);
    return () => window.clearInterval(id);
  }, [ms, enabled]);
}
