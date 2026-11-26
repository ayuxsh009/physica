export interface Telemetry {
  robot_id: string; sequence: number; x: number; y: number; theta: number;
  linear: number; angular: number; mode: number; autonomy_state: string;
}
export interface Safety { level: number; violations: string[]; min_obstacle: number; estop: boolean }
export interface DetectedObject {
  class: string; confidence: number; track_id: number; bearing: number;
  distance: number | null; bbox: number[]; detector: string;
}
export interface Navigation {
  active: boolean; goal: string | null;
  feedback: Record<string, unknown> | null;
  result: { success?: boolean; reason?: string; completed?: number } | null;
}
export interface MetricSample {
  t?: number; cpu_percent?: number; memory_mb?: number; loop_hz?: number; loop_jitter_ms?: number;
  loop_exec_ms?: number; command_latency_ms_mean?: number; command_latency_ms_p99?: number;
  throughput_hz?: number; dropped?: number;
}
export interface RobotState {
  connected: boolean; telemetry: Telemetry | null; safety: Safety | null; autonomy_state: string;
  objects: DetectedObject[]; obstacles: { front: number; left: number; right: number; rear: number } | null;
  path: [number, number][]; scan_points: [number, number][];
  ground_truth: { x: number; y: number; theta: number } | null;
  navigation: Navigation; metrics: Record<string, MetricSample>; last_update: number;
  map_version: number; bridge: string; mode_names?: string[]; safety_names?: string[]; perception_ms?: number;
}
export interface MapData {
  width: number; height: number; resolution: number; origin: [number, number]; data: string; version: number;
}
export interface LogEntry { t: number; level: string; node: string; msg: string }

export const MODE_NAMES = ['IDLE', 'MANUAL', 'AUTONOMOUS', 'EXTERNAL'];
export const SAFETY_NAMES = ['OK', 'LIMITED', 'BLOCKED', 'ESTOP', 'FAULT'];
export const SAFETY_COLORS = ['bg-emerald-600', 'bg-amber-500', 'bg-orange-600', 'bg-red-600', 'bg-fuchsia-700'];
