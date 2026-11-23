#!/usr/bin/env python3
# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Physica benchmark suite. Starts the benchmark stack, runs 8 scenarios, writes
results/<timestamp>/{results.json, *.csv, report.md, *.png}.

    scripts/ros_shell.sh python3 benchmarks/run_benchmarks.py [--quick] [--only s1,s4]

Scenarios
  s1 command_latency   Python -> C++ -> Python ping/pong at 10/100/500/1000 Hz (one-way + RTT, loss)
  s2 throughput        max-rate burst Python -> C++ (delivered rate, loss), reliable depth 100
  s3 control_loop      motion_controller 50 Hz loop period jitter / exec time, idle vs CPU load
  s4 tcp_rtt           SDK ECHO round trip through the C++ gateway, idle vs CPU load
  s5 udp_telemetry     UDP telemetry loss + inter-arrival jitter at 10 Hz
  s6 estop_response    e-stop -> wheel command zero, ROS service path and network path
  s7 end_to_end        SDK MOVE -> first non-zero wheel command (gateway+3 control loops)
  s8 qos_dds           ping latency at 100 Hz: {FastDDS, CycloneDDS} x {reliable, best effort}

All timing uses CLOCK_MONOTONIC on one host. No simulator is running (use_sim_time false,
LiDAR requirement disabled); this measures the software stack, not the simulator.
"""

import argparse
import csv
import json
import multiprocessing as mp
import os
import platform
import random
import signal
import statistics
import subprocess
import sys
import threading
import time
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'sdk', 'python'))

PORT = 7460


# ------------------------------------------------------------------------------ helpers
def pct(xs, p):
    if not xs:
        return float('nan')
    s = sorted(xs)
    k = max(0, min(len(s) - 1, int(round(p / 100.0 * (len(s) - 1)))))
    return s[k]


def summary(xs):
    if not xs:
        return {'n': 0}
    return {'n': len(xs), 'mean': statistics.fmean(xs), 'p50': pct(xs, 50), 'p95': pct(xs, 95),
            'p99': pct(xs, 99), 'max': max(xs), 'min': min(xs),
            'stdev': statistics.pstdev(xs) if len(xs) > 1 else 0.0}


def busy(stop):
    x = 0
    while not stop.is_set():
        x += 1


class CpuLoad:
    """N busy-looping processes (default: one per CPU). Uses the 'spawn' start method: forking
    a process that runs rclpy/DDS threads is unsafe."""

    def __init__(self, n=None):
        self.n = n or os.cpu_count()
        self.mp = mp.get_context('spawn')
        self.stop = self.mp.Event()
        self.procs = []

    def __enter__(self):
        self.procs = [self.mp.Process(target=busy, args=(self.stop,), daemon=True) for _ in range(self.n)]
        for p in self.procs:
            p.start()
        time.sleep(1.5)
        return self

    def __exit__(self, *a):
        self.stop.set()
        for p in self.procs:
            p.join(3)
            if p.is_alive():
                p.terminate()
                p.join(1)
        time.sleep(2.0)  # let the system settle before the next measurement


def write_csv(path, header, rows):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


# ------------------------------------------------------------------------------ ping worker
def ping_worker(rate, duration, reliable, out_path, burst=False, suffix=''):
    """Runs in its own process so RMW_IMPLEMENTATION can differ per run."""
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from physica_interfaces.msg import RobotCommand
    rclpy.init()
    node = rclpy.create_node(f'bench_ping_{os.getpid()}')
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
    recv = {}
    lock = threading.Lock()

    def on_pong(m):
        now = time.monotonic_ns()
        probe = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        with lock:
            recv[m.command_id] = (m.sent_monotonic_ns, probe, now)
    node.create_subscription(RobotCommand, '/physica/bench/pong' + suffix, on_pong, qos)
    pub = node.create_publisher(RobotCommand, '/physica/bench/ping' + suffix, qos)
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    # wait for discovery of the probe (both directions)
    end = time.monotonic() + 15
    while (pub.get_subscription_count() == 0 or node.count_publishers('/physica/bench/pong' + suffix) == 0) \
            and time.monotonic() < end:
        time.sleep(0.05)
    time.sleep(1.0)
    msg = RobotCommand()
    sent = 0
    t0 = time.monotonic()
    period = 1.0 / rate if rate else 0.0
    nxt = t0
    while time.monotonic() - t0 < duration:
        sent += 1
        msg.command_id = sent
        msg.sent_monotonic_ns = time.monotonic_ns()
        pub.publish(msg)
        if not burst:
            nxt += period
            d = nxt - time.monotonic()
            if d > 0:
                time.sleep(d)
    elapsed = time.monotonic() - t0
    time.sleep(1.0)  # drain
    with lock:
        samples = list(recv.values())
    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()
    with open(out_path, 'w') as f:
        json.dump({'sent': sent, 'elapsed_s': elapsed, 'samples': samples,
                   'rmw': os.environ.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp (default)')}, f)


def run_ping(rate, duration, reliable=True, rmw=None, burst=False, tag='ping'):
    out = f'/tmp/physica_{tag}_{os.getpid()}_{time.monotonic_ns()}.json'
    env = dict(os.environ)
    probe = None
    suffix = ''
    if rmw or not reliable:
        # Dedicated probe on its own topics so the stack's probe (FastDDS, reliable) cannot
        # answer: DDS vendors interoperate, two responders would bias the result.
        suffix = '_' + tag
        if rmw:
            env['RMW_IMPLEMENTATION'] = rmw
        probe = subprocess.Popen(['ros2', 'run', 'physica_benchmark', 'latency_probe', '--ros-args',
                                  '-r', f'__node:=latency_probe{suffix}',
                                  '-r', f'/physica/bench/ping:=/physica/bench/ping{suffix}',
                                  '-r', f'/physica/bench/pong:=/physica/bench/pong{suffix}',
                                  '-p', f'reliable:={str(reliable).lower()}'],
                                 env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                 start_new_session=True)
    try:
        p = subprocess.run([sys.executable, __file__, '--ping-worker', str(rate), str(duration),
                            '1' if reliable else '0', out, '1' if burst else '0', suffix],
                           env=env, timeout=duration + 60)
    finally:
        if probe:
            os.killpg(probe.pid, signal.SIGINT)
            try:
                probe.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(probe.pid, signal.SIGKILL)
                probe.wait(5)
    if p.returncode != 0:
        raise RuntimeError('ping worker failed')
    with open(out) as f:
        d = json.load(f)
    os.unlink(out)
    s = d['samples']
    # Each pong is counted once even if two probes answered (dedup by command_id in worker).
    one_way = [(probe - sent) / 1e6 for sent, probe, _ in s]
    rtt = [(now - sent) / 1e6 for sent, _, now in s]
    return d, one_way, rtt


# ------------------------------------------------------------------------------ SDK worker
def sdk_worker():
    """Line protocol on stdin/stdout (JSON). Runs the SDK in its own process so its heartbeat
    and UDP threads never compete for the GIL with the rclpy executor of the runner."""
    from physica_sdk import Mode, PhysicaClient
    c = PhysicaClient('127.0.0.1', PORT, name=f'bench_{os.getpid()}')
    seqs, arrivals = [], []
    c.on_telemetry(lambda t: (seqs.append(t.sequence), arrivals.append(t.received_monotonic_ns)))
    print(json.dumps({'ok': True, 'session': c.session_id}), flush=True)
    for line in sys.stdin:
        cmd = line.split()
        if not cmd:
            continue
        r = {'ok': True}
        try:
            if cmd[0] == 'rtt':
                r['rtt_ms'] = [c.echo(b'x' * 32) * 1e3 for _ in range(int(cmd[1]))]
            elif cmd[0] == 'telemetry':
                seqs.clear()
                arrivals.clear()
                time.sleep(float(cmd[1]))
                r['seqs'], r['arrivals'] = list(seqs), list(arrivals)
            elif cmd[0] == 'mode':
                c.set_mode(Mode(int(cmd[1])))
            elif cmd[0] == 'estop':
                r['t0'] = time.monotonic_ns()
                c.estop('bench')
            elif cmd[0] == 'move':
                r['t0'] = time.monotonic_ns()
                c.move(float(cmd[1]), float(cmd[2]), ttl_s=float(cmd[3]))
            elif cmd[0] == 'stop':
                c.stop()
            elif cmd[0] == 'quit':
                break
        except Exception as e:  # noqa: BLE001
            r = {'ok': False, 'error': repr(e)}
        print(json.dumps(r), flush=True)
    c.close()


class SdkProxy:

    def __init__(self):
        self.p = subprocess.Popen([sys.executable, __file__, '--sdk-worker'], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True, bufsize=1)
        hello = json.loads(self.p.stdout.readline())
        if not hello.get('ok'):
            raise RuntimeError('sdk worker failed to connect')

    def __call__(self, *cmd):
        self.p.stdin.write(' '.join(str(c) for c in cmd) + '\n')
        self.p.stdin.flush()
        r = json.loads(self.p.stdout.readline())
        if not r.get('ok'):
            raise RuntimeError(r.get('error'))
        return r

    def close(self):
        try:
            self('quit')
        except Exception:  # noqa: BLE001
            pass
        self.p.wait(5)

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


# ------------------------------------------------------------------------------ ROS harness
class Harness:

    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Float64MultiArray
        from physica_interfaces.msg import PerformanceMetrics, RobotCommand
        from physica_interfaces.srv import EmergencyStop, ResetRobot, SetControlMode
        self.RobotCommand, self.EmergencyStop, self.ResetRobot, self.SetControlMode = \
            RobotCommand, EmergencyStop, ResetRobot, SetControlMode
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('benchmark_runner')
        self.lock = threading.Lock()
        self.wheels = None
        self.wheel_events = []  # (monotonic_ns, left, right)
        self.metrics = []
        self.node.create_subscription(Float64MultiArray, '/wheel_velocity_controller/commands', self._on_wheels, 50)
        self.node.create_subscription(PerformanceMetrics, '/physica/metrics', self._on_metrics, 50)
        from rclpy.duration import Duration
        self.cmd_pub = self.node.create_publisher(
            RobotCommand, '/physica/cmd/manual',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                       deadline=Duration(nanoseconds=200_000_000)))
        self.estop = self.node.create_client(EmergencyStop, '/physica/emergency_stop')
        self.reset = self.node.create_client(ResetRobot, '/physica/reset_robot')
        self.mode = self.node.create_client(SetControlMode, '/physica/set_control_mode')
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        self.cmd_id = 0

    def _on_wheels(self, m):
        now = time.monotonic_ns()
        with self.lock:
            self.wheels = (m.data[0], m.data[1])
            self.wheel_events.append((now, m.data[0], m.data[1]))
            if len(self.wheel_events) > 5000:
                del self.wheel_events[:1000]

    def _on_metrics(self, m):
        with self.lock:
            self.metrics.append((time.monotonic(), m))

    def call(self, cli, req, timeout=10):
        assert cli.wait_for_service(timeout_sec=timeout), cli.srv_name
        fut = cli.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.002)
        return fut.result()

    def manual(self, v, w):
        self.cmd_id += 1
        m = self.RobotCommand(command_id=self.cmd_id, sent_monotonic_ns=time.monotonic_ns(),
                              source=0, linear_x=float(v), angular_z=float(w), ttl_s=0.3)
        self.cmd_pub.publish(m)

    def wait_wheels(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                w = self.wheels
            if w is not None and pred(w):
                return True
            time.sleep(0.001)
        return False

    def close(self):
        self.ex.shutdown()
        self.node.destroy_node()
        self.rclpy.shutdown()


# ------------------------------------------------------------------------------ scenarios
def s1_command_latency(ctx):
    rows, res = [], {}
    for rate in ctx['rates']:
        d, one_way, rtt = run_ping(rate, ctx['dur'], tag=f's1_{rate}')
        loss = 1 - len(d['samples']) / max(1, d['sent'])
        res[f'{rate}hz'] = {'sent': d['sent'], 'received': len(d['samples']), 'loss_pct': 100 * loss,
                            'one_way_ms': summary(one_way), 'rtt_ms': summary(rtt)}
        rows += [(rate, ow, r) for ow, r in zip(one_way, rtt)]
        print(f'  s1 {rate:>5} Hz: one-way p50 {pct(one_way, 50):.3f} ms p99 {pct(one_way, 99):.3f} ms, '
              f'loss {100 * loss:.2f}%')
    write_csv(os.path.join(ctx['out'], 's1_command_latency.csv'), ['rate_hz', 'one_way_ms', 'rtt_ms'], rows)
    ctx['plots']['s1'] = rows
    return res


def s2_throughput(ctx):
    d, one_way, _ = run_ping(0, min(5.0, ctx['dur']), burst=True, tag='s2')
    rec = len(d['samples'])
    res = {'sent': d['sent'], 'received': rec, 'offered_rate_hz': d['sent'] / d['elapsed_s'],
           'delivered_rate_hz': rec / d['elapsed_s'], 'loss_pct': 100 * (1 - rec / max(1, d['sent'])),
           'one_way_ms_under_burst': summary(one_way)}
    print(f"  s2 offered {res['offered_rate_hz']:.0f} msg/s, delivered {res['delivered_rate_hz']:.0f} msg/s, "
          f"loss {res['loss_pct']:.2f}%, one-way p99 {pct(one_way, 99):.2f} ms")
    return res


def _loop_window(h, seconds):
    with h.lock:
        h.metrics.clear()
    time.sleep(seconds)
    with h.lock:
        ms = [m for _, m in h.metrics if m.node_name == 'motion_controller']
    return {'windows': len(ms),
            'frequency_hz': summary([m.control_loop_frequency_hz for m in ms]),
            'mean_jitter_ms': summary([m.control_loop_jitter_ms for m in ms]),
            'p99_jitter_ms': summary([m.control_loop_jitter_p99_ms for m in ms]),
            'max_jitter_ms': summary([m.control_loop_jitter_max_ms for m in ms]),
            'overruns': (ms[-1].control_loop_overruns - ms[0].control_loop_overruns) if ms else 0,
            'exec_time_ms': summary([m.control_loop_exec_time_ms for m in ms]),
            'cpu_percent': summary([m.cpu_percent for m in ms])}, ms


def s3_control_loop(ctx):
    h = ctx['h']
    idle, ms_i = _loop_window(h, ctx['loop_s'])
    with CpuLoad():
        load, ms_l = _loop_window(h, ctx['loop_s'])
    rows = [('idle', m.control_loop_frequency_hz, m.control_loop_jitter_ms, m.control_loop_exec_time_ms) for m in ms_i]
    rows += [('load', m.control_loop_frequency_hz, m.control_loop_jitter_ms, m.control_loop_exec_time_ms) for m in ms_l]
    write_csv(os.path.join(ctx['out'], 's3_control_loop.csv'), ['condition', 'freq_hz', 'mean_jitter_ms', 'exec_ms'], rows)
    ctx['plots']['s3'] = rows
    print(f"  s3 jitter idle {idle['mean_jitter_ms'].get('mean', float('nan')):.3f} ms, "
          f"load {load['mean_jitter_ms'].get('mean', float('nan')):.3f} ms (1 s window means)")
    return {'nominal_hz': 50, 'idle': idle, 'cpu_load': load, 'load_processes': os.cpu_count()}


def s4_tcp_rtt(ctx):
    with SdkProxy() as c:
        c('rtt', 50)
        idle = c('rtt', ctx['n_rtt'])['rtt_ms']
        with CpuLoad():
            load = c('rtt', ctx['n_rtt'])['rtt_ms']
    write_csv(os.path.join(ctx['out'], 's4_tcp_rtt.csv'), ['condition', 'rtt_ms'],
              [('idle', x) for x in idle] + [('load', x) for x in load])
    ctx['plots']['s4'] = (idle, load)
    print(f'  s4 RTT idle p50 {pct(idle, 50):.3f} ms p99 {pct(idle, 99):.3f} ms | '
          f'load p50 {pct(load, 50):.3f} p99 {pct(load, 99):.3f}')
    return {'idle_ms': summary(idle), 'cpu_load_ms': summary(load)}


def s5_udp_telemetry(ctx):
    with SdkProxy() as c:
        r = c('telemetry', ctx['udp_s'])
    seqs, arrivals = r['seqs'], r['arrivals']
    if len(seqs) < 2:
        return {'error': 'no telemetry received'}
    expected = max(seqs) - min(seqs) + 1
    gaps = [(b - a) / 1e6 for a, b in zip(arrivals, arrivals[1:])]
    res = {'received': len(seqs), 'expected': expected, 'loss_pct': 100 * (1 - len(set(seqs)) / expected),
           'duplicates': len(seqs) - len(set(seqs)), 'out_of_order': sum(1 for a, b in zip(seqs, seqs[1:]) if b < a),
           'inter_arrival_ms': summary(gaps), 'nominal_period_ms': 100.0}
    print(f"  s5 UDP telemetry {res['received']}/{expected} received, loss {res['loss_pct']:.2f}%, "
          f"inter-arrival p50 {pct(gaps, 50):.1f} p99 {pct(gaps, 99):.1f} ms")
    return res


def _estop_trial(h, trigger):
    """trigger() performs the e-stop and returns its CLOCK_MONOTONIC start time (ns)."""
    moving = lambda w: abs(w[0]) > 1.0  # noqa: E731
    h.call(h.mode, h.SetControlMode.Request(mode=1))
    end = time.monotonic() + 5
    while not h.wait_wheels(moving, 0.05) and time.monotonic() < end:
        h.manual(0.3, 0.0)
    stop_stream = threading.Event()

    def stream():
        while not stop_stream.is_set():
            h.manual(0.3, 0.0)
            time.sleep(0.02)
    t = threading.Thread(target=stream, daemon=True)
    t.start()
    time.sleep(random.uniform(0.0, 0.02))  # random phase w.r.t. the 50 Hz loops
    t0 = trigger()
    ok = h.wait_wheels(lambda w: w[0] == 0.0 and w[1] == 0.0, 2.0)
    with h.lock:
        zero_t = next((ts for ts, l, r in h.wheel_events if ts >= t0 and l == 0.0 and r == 0.0), None)
    stop_stream.set()
    t.join()
    h.call(h.reset, h.ResetRobot.Request(clear_estop=True, confirmation='RESET'))
    time.sleep(0.3)
    return (zero_t - t0) / 1e6 if ok and zero_t else float('nan')


def s6_estop_response(ctx):
    h = ctx['h']

    def ros_trigger():
        t0 = time.monotonic_ns()
        h.call(h.estop, h.EmergencyStop.Request(reason='bench'))
        return t0
    ros = [_estop_trial(h, ros_trigger) for _ in range(ctx['n_estop'])]
    with SdkProxy() as c:
        net = [_estop_trial(h, lambda: c('estop')['t0']) for _ in range(ctx['n_estop'])]
    write_csv(os.path.join(ctx['out'], 's6_estop.csv'), ['path', 'latency_ms'],
              [('ros_service', x) for x in ros] + [('network', x) for x in net])
    ctx['plots']['s6'] = (ros, net)
    okr, okn = [x for x in ros if x == x], [x for x in net if x == x]
    print(f'  s6 e-stop->wheel zero: ROS p50 {pct(okr, 50):.1f} ms max {max(okr, default=float("nan")):.1f} | '
          f'network p50 {pct(okn, 50):.1f} max {max(okn, default=float("nan")):.1f}')
    return {'ros_service_ms': summary(okr), 'network_ms': summary(okn),
            'failures': len(ros) + len(net) - len(okr) - len(okn),
            'note': 'measured to the first zero wheel command published by diff_drive_driver'}


def s7_end_to_end(ctx):
    h = ctx['h']
    lat = []
    with SdkProxy() as c:
        c('mode', 3)
        for i in range(ctx['n_e2e']):
            c('stop')
            h.wait_wheels(lambda w: w[0] == 0.0, 2.0)
            time.sleep(0.15 + 0.0037 * (i % 7))  # de-phase from the 50 Hz loops
            t0 = c('move', 0.3, 0.0, 0.5)['t0']
            if h.wait_wheels(lambda w: w[0] > 0.0, 1.0):
                with h.lock:
                    ts = next((t for t, l, _ in h.wheel_events if t >= t0 and l > 0.0), None)
                if ts:
                    lat.append((ts - t0) / 1e6)
        c('stop')
        c('mode', 0)
    write_csv(os.path.join(ctx['out'], 's7_end_to_end.csv'), ['latency_ms'], [(x,) for x in lat])
    ctx['plots']['s7'] = lat
    print(f'  s7 SDK MOVE -> wheel command: p50 {pct(lat, 50):.1f} ms p99 {pct(lat, 99):.1f} ms (n={len(lat)})')
    return {'latency_ms': summary(lat),
            'note': 'TCP + gateway + motion_controller (50 Hz) + safety_controller (50 Hz) + driver (50 Hz)'}


def s8_qos_dds(ctx):
    res, rows = {}, []
    for rmw in ('rmw_fastrtps_cpp', 'rmw_cyclonedds_cpp'):
        for reliable in (True, False):
            key = f"{rmw.replace('rmw_', '').replace('_cpp', '')}_{'reliable' if reliable else 'best_effort'}"
            try:
                d, ow, rtt = run_ping(100, ctx['dur'], reliable=reliable, rmw=rmw, tag=f's8_{key}')
            except Exception as e:  # noqa: BLE001
                res[key] = {'error': str(e)}
                continue
            res[key] = {'sent': d['sent'], 'received': len(d['samples']),
                        'loss_pct': 100 * (1 - len(d['samples']) / max(1, d['sent'])),
                        'one_way_ms': summary(ow), 'rtt_ms': summary(rtt)}
            rows.append((key, pct(ow, 50), pct(ow, 99), res[key]['loss_pct']))
            print(f'  s8 {key:28s} one-way p50 {pct(ow, 50):.3f} p99 {pct(ow, 99):.3f} ms loss {res[key]["loss_pct"]:.2f}%')
    ctx['plots']['s8'] = rows
    return res


SCENARIOS = [('s1', 'command_latency', s1_command_latency), ('s2', 'throughput', s2_throughput),
             ('s3', 'control_loop', s3_control_loop), ('s4', 'tcp_rtt', s4_tcp_rtt),
             ('s5', 'udp_telemetry', s5_udp_telemetry), ('s6', 'estop_response', s6_estop_response),
             ('s7', 'end_to_end', s7_end_to_end), ('s8', 'qos_dds', s8_qos_dds)]


# ------------------------------------------------------------------------------ report
def plots(ctx):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out, P = ctx['out'], ctx['plots']
    files = []
    if 's1' in P:
        fig, ax = plt.subplots(figsize=(7, 4))
        for rate in sorted({r[0] for r in P['s1']}):
            xs = sorted(r[1] for r in P['s1'] if r[0] == rate)
            ax.plot(xs, [i / len(xs) for i in range(len(xs))], label=f'{rate} Hz')
        ax.set_xscale('log')
        ax.set_xlabel('one-way latency (ms, log)')
        ax.set_ylabel('CDF')
        ax.set_title('S1 Python -> C++ RobotCommand latency')
        ax.legend()
        ax.grid(alpha=.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, 's1_latency_cdf.png'), dpi=110)
        files.append('s1_latency_cdf.png')
    if 's3' in P:
        fig, ax = plt.subplots(figsize=(7, 4))
        for cond in ('idle', 'load'):
            ax.plot([r[2] for r in P['s3'] if r[0] == cond], marker='.', label=cond)
        ax.set_xlabel('1 s window')
        ax.set_ylabel('mean |period - 20 ms| (ms)')
        ax.set_title('S3 motion_controller loop jitter (50 Hz)')
        ax.legend()
        ax.grid(alpha=.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, 's3_loop_jitter.png'), dpi=110)
        files.append('s3_loop_jitter.png')
    if 's4' in P:
        fig, ax = plt.subplots(figsize=(7, 4))
        for xs, lab in zip(P['s4'], ('idle', 'CPU load')):
            s = sorted(xs)
            ax.plot(s, [i / len(s) for i in range(len(s))], label=lab)
        ax.set_xscale('log')
        ax.set_xlabel('TCP ECHO RTT (ms, log)')
        ax.set_ylabel('CDF')
        ax.set_title('S4 SDK <-> gateway round trip')
        ax.legend()
        ax.grid(alpha=.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, 's4_tcp_rtt_cdf.png'), dpi=110)
        files.append('s4_tcp_rtt_cdf.png')
    if 's6' in P or 's7' in P:
        fig, ax = plt.subplots(figsize=(7, 4))
        data, labels = [], []
        if 's6' in P:
            data += [[x for x in P['s6'][0] if x == x], [x for x in P['s6'][1] if x == x]]
            labels += ['e-stop (ROS srv)', 'e-stop (network)']
        if 's7' in P:
            data.append(P['s7'])
            labels.append('SDK MOVE -> wheels')
        ax.boxplot(data, tick_labels=labels) if 'tick_labels' in ax.boxplot.__code__.co_varnames else ax.boxplot(data, labels=labels)
        ax.set_ylabel('ms')
        ax.set_title('S6/S7 command-to-actuator latency')
        ax.grid(alpha=.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, 's6_s7_actuation.png'), dpi=110)
        files.append('s6_s7_actuation.png')
    if P.get('s8'):
        fig, ax = plt.subplots(figsize=(7, 4))
        keys = [r[0] for r in P['s8']]
        x = range(len(keys))
        ax.bar([i - 0.2 for i in x], [r[1] for r in P['s8']], 0.4, label='p50')
        ax.bar([i + 0.2 for i in x], [r[2] for r in P['s8']], 0.4, label='p99')
        ax.set_xticks(list(x))
        ax.set_xticklabels(keys, rotation=15, fontsize=8)
        ax.set_ylabel('one-way latency (ms)')
        ax.set_title('S8 DDS vendor x reliability @100 Hz')
        ax.legend()
        ax.grid(alpha=.3, axis='y')
        fig.tight_layout()
        fig.savefig(os.path.join(out, 's8_qos_dds.png'), dpi=110)
        files.append('s8_qos_dds.png')
    return files


def fmt(d, k='p50'):
    v = d.get(k) if isinstance(d, dict) else None
    return f'{v:.3f}' if isinstance(v, (int, float)) and v == v else 'n/a'


def report(ctx, results, files):
    R = {k: v for k, v in results['scenarios'].items() if isinstance(v, dict) and 'error' not in v}
    failed = {k: v['error'] for k, v in results['scenarios'].items() if isinstance(v, dict) and 'error' in v}
    L = [f"# Physica benchmark report", '', f"Run: {results['meta']['timestamp']} · "
         f"mode: {'quick' if results['meta']['quick'] else 'full'}", '',
         '## Environment', '']
    for k, v in results['meta'].items():
        if k not in ('timestamp', 'quick'):
            L.append(f'- **{k}**: {v}')
    L += ['', '> Single host, CLOCK_MONOTONIC. No simulator running. Not a real-time OS: numbers are',
          '> distributions measured on this machine, not guarantees.', '']
    if 'command_latency' in R:
        L += ['## S1 Command latency (Python publisher -> C++ latency_probe)', '',
              '| rate | sent | loss % | one-way p50 | p95 | p99 | max | RTT p50 | RTT p99 |', '|---|---|---|---|---|---|---|---|---|']
        for k, v in R['command_latency'].items():
            ow, rt = v['one_way_ms'], v['rtt_ms']
            L.append(f"| {k} | {v['sent']} | {v['loss_pct']:.2f} | {fmt(ow)} | {fmt(ow, 'p95')} | {fmt(ow, 'p99')} | "
                     f"{fmt(ow, 'max')} | {fmt(rt)} | {fmt(rt, 'p99')} |")
        L += ['', 'All values in ms.', '']
    if 'throughput' in R:
        t = R['throughput']
        L += ['## S2 Throughput (burst, reliable, depth 100)', '',
              f"Offered {t['offered_rate_hz']:.0f} msg/s, delivered {t['delivered_rate_hz']:.0f} msg/s, "
              f"loss {t['loss_pct']:.2f}%, one-way p99 under burst {fmt(t['one_way_ms_under_burst'], 'p99')} ms.", '']
    if 'control_loop' in R:
        c = R['control_loop']
        L += ['## S3 Control loop timing (motion_controller, 50 Hz, std::thread + sleep_until)', '',
              '| condition | freq mean (Hz) | jitter mean (ms) | jitter p99 (ms) | jitter max (ms) | exec mean (ms) | overruns |',
              '|---|---|---|---|---|---|---|']
        for name, k in (('idle', 'idle'), (f"{c['load_processes']} busy processes", 'cpu_load')):
            d = c[k]
            L.append(f"| {name} | {fmt(d['frequency_hz'], 'mean')} | {fmt(d['mean_jitter_ms'], 'mean')} | "
                     f"{fmt(d['p99_jitter_ms'], 'max')} | {fmt(d['max_jitter_ms'], 'max')} | "
                     f"{fmt(d['exec_time_ms'], 'mean')} | {d['overruns']} |")
        L += ['', 'Jitter = |actual period - 20 ms|. Mean per 1 s window averaged; p99 and max are the worst',
              'values seen in any window of the run (PerformanceMetrics, 1000-sample sliding window).', '']
    if 'tcp_rtt' in R:
        t = R['tcp_rtt']
        L += ['## S4 TCP round trip (SDK ECHO through the C++ gateway)', '',
              '| condition | n | p50 | p95 | p99 | max |', '|---|---|---|---|---|---|']
        for name, k in (('idle', 'idle_ms'), ('CPU load', 'cpu_load_ms')):
            d = t[k]
            L.append(f"| {name} | {d['n']} | {fmt(d)} | {fmt(d, 'p95')} | {fmt(d, 'p99')} | {fmt(d, 'max')} |")
        L.append('')
    if 'udp_telemetry' in R:
        u = R['udp_telemetry']
        if 'error' in u:
            L += ['## S5 UDP telemetry', '', f"Error: {u['error']}", '']
        else:
            L += ['## S5 UDP telemetry (10 Hz, localhost)', '',
                  f"Received {u['received']}/{u['expected']} (loss {u['loss_pct']:.2f}%), duplicates {u['duplicates']}, "
                  f"out-of-order {u['out_of_order']}. Inter-arrival p50 {fmt(u['inter_arrival_ms'])} ms, "
                  f"p99 {fmt(u['inter_arrival_ms'], 'p99')} ms (nominal 100 ms).", '']
    if 'estop_response' in R:
        e = R['estop_response']
        L += ['## S6 Emergency stop response (trigger -> first zero wheel command)', '',
              '| path | n | p50 | p95 | max |', '|---|---|---|---|---|']
        for name, k in (('ROS service', 'ros_service_ms'), ('network ESTOP (SDK)', 'network_ms')):
            d = e[k]
            L.append(f"| {name} | {d['n']} | {fmt(d)} | {fmt(d, 'p95')} | {fmt(d, 'max')} |")
        L += ['', f"Failures: {e['failures']}.", '']
    if 'end_to_end' in R:
        d = R['end_to_end']['latency_ms']
        L += ['## S7 End-to-end command latency (SDK MOVE -> first non-zero wheel command)', '',
              f"n={d['n']}, p50 {fmt(d)} ms, p95 {fmt(d, 'p95')} ms, p99 {fmt(d, 'p99')} ms, max {fmt(d, 'max')} ms. "
              'Path: TCP, gateway, motion_controller, safety_controller, diff_drive_driver, each of the '
              'three loops at 50 Hz (worst case ~3 x 20 ms of sampling delay).', '']
    if 'qos_dds' in R:
        L += ['## S8 QoS / DDS comparison (100 Hz ping)', '',
              '| configuration | loss % | one-way p50 | p99 | RTT p50 |', '|---|---|---|---|---|']
        for k, v in R['qos_dds'].items():
            if 'error' in v:
                L.append(f'| {k} | error: {v["error"]} | | | |')
            else:
                L.append(f"| {k} | {v['loss_pct']:.2f} | {fmt(v['one_way_ms'])} | {fmt(v['one_way_ms'], 'p99')} | "
                         f"{fmt(v['rtt_ms'])} |")
        L.append('')
    if failed:
        L += ['## Failed scenarios', ''] + [f'- **{k}**: `{v}`' for k, v in failed.items()] + ['']
    if files:
        L += ['## Plots', ''] + [f'![{f}]({f})' for f in files] + ['']
    with open(os.path.join(ctx['out'], 'report.md'), 'w') as f:
        f.write('\n'.join(L))


def meta(quick):
    cpu = 'unknown'
    try:
        with open('/proc/cpuinfo') as f:
            cpu = next(line.split(':', 1)[1].strip() for line in f if line.startswith('model name'))
    except Exception:  # noqa: BLE001
        pass
    return {'timestamp': datetime.now().isoformat(timespec='seconds'), 'quick': quick, 'cpu': cpu,
            'logical_cpus': os.cpu_count(), 'kernel': platform.release(), 'python': platform.python_version(),
            'ros_distro': os.environ.get('ROS_DISTRO', '?'),
            'default_rmw': os.environ.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
            'container': 'yes (podman, ros:jazzy-ros-base + deps)' if os.path.exists('/run/.containerenv') else 'no'}


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '--sdk-worker':
        sdk_worker()
        return
    if len(sys.argv) > 1 and sys.argv[1] == '--ping-worker':
        rate, dur, rel, out, burst = sys.argv[2:7]
        suffix = sys.argv[7] if len(sys.argv) > 7 else ''
        ping_worker(float(rate), float(dur), rel == '1', out, burst == '1', suffix)
        return
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--quick', action='store_true', help='short runs (smoke test, ~2 min)')
    ap.add_argument('--only', default='', help='comma-separated scenario ids, e.g. s1,s4')
    ap.add_argument('--out', default=os.path.join(HERE, 'results'))
    a = ap.parse_args()
    only = {x.strip() for x in a.only.split(',') if x.strip()}
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
    out = os.path.join(a.out, stamp)
    os.makedirs(out, exist_ok=True)
    q = a.quick
    ctx = {'out': out, 'plots': {}, 'rates': [10, 100, 500, 1000], 'dur': 3.0 if q else 10.0,
           'loop_s': 5 if q else 20, 'n_rtt': 300 if q else 2000, 'udp_s': 5 if q else 30,
           'n_estop': 5 if q else 20, 'n_e2e': 10 if q else 50}

    print(f'starting benchmark stack (tcp {PORT}) ...')
    stack = subprocess.Popen(['ros2', 'launch', 'physica_benchmark', 'bench_stack.launch.py', f'tcp_port:={PORT}'],
                             stdout=open(os.path.join(out, 'stack.log'), 'w'), stderr=subprocess.STDOUT,
                             start_new_session=True)
    results = {'meta': meta(q), 'scenarios': {}}
    try:
        h = Harness()
        ctx['h'] = h
        if not h.mode.wait_for_service(timeout_sec=30):
            raise RuntimeError('stack did not start (see stack.log)')
        time.sleep(3.0)
        for sid, name, fn in SCENARIOS:
            if only and sid not in only:
                continue
            print(f'[{sid}] {name}')
            t0 = time.monotonic()
            try:
                results['scenarios'][name] = fn(ctx)
            except Exception as e:  # noqa: BLE001
                results['scenarios'][name] = {'error': repr(e)}
                print(f'  {sid} FAILED: {e!r}')
            results['scenarios'][name + '_duration_s'] = round(time.monotonic() - t0, 1)
        h.close()
    finally:
        os.killpg(stack.pid, signal.SIGINT)
        try:
            stack.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(stack.pid, signal.SIGKILL)
    with open(os.path.join(out, 'results.json'), 'w') as f:
        json.dump(results, f, indent=2, default=float)
    files = plots(ctx)
    report(ctx, results, files)
    latest = os.path.join(a.out, 'latest')
    if os.path.islink(latest) or os.path.exists(latest):
        os.unlink(latest)
    os.symlink(stamp, latest)
    print(f'results: {out}/report.md')


if __name__ == '__main__':
    main()
