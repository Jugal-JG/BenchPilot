// What the BenchPilot API sends (benchpilot/api/live.py, runner.py, app.py).
// Every number in these is a simulation number.

import type { BenchHello, BenchMessage } from "./bench3d.ts";

export type StepStatus = "pending" | "running" | "retrying" | "ok" | "failed" | "timeout" | "aborted" | "skipped";

export interface StepView {
  id: string;
  machine: string;
  action: string;
  description: string;
  status: StepStatus;
  attempts: number;
  duration_s: number | null;
  error: string | null;
  sim_seconds: number | null;
}

export interface MachineView {
  state: string;
  detail: string;
  holding_plate: boolean | null;
}

export interface RunEvent {
  ts?: string;
  event: string;
  step_id?: string | null;
  state?: string;
  [key: string]: unknown;
}

export interface QcView {
  passed: boolean | null;
  checks: Record<string, Record<string, unknown>> | string | null;
}

export interface RunView {
  run_id: string;
  plan: string | null;
  mode: string;
  options: Record<string, unknown>;
  state: string;
  finished: boolean;
  current_step: string | null;
  steps: StepView[];
  machines: Record<string, MachineView>;
  failure_category: string | null;
  failed_step: string | null;
  message: string;
  qc: QcView | null;
  faults: string[];
  started_at: string | null;
  ended_at: string | null;
  duration_s: number | null;
  abort_requested: boolean;
  n_events: number;
  simulated: true;
  events?: RunEvent[];
  log?: string;
}

export interface PlanStep {
  id: string;
  machine: string;
  action: string;
  description: string;
  timeout_s: number;
}

export interface PlanInfo {
  id: string;
  file: string;
  valid: boolean;
  error?: string;
  name?: string;
  description?: string;
  machines?: string[];
  n_steps?: number;
  steps?: PlanStep[];
}

export interface FaultKindInfo {
  kind: string;
  text: string;
}

export interface FaultMenu {
  step_faults: FaultKindInfo[];
  machine_faults: FaultKindInfo[];
  categories: Record<string, string>;
  rules: string[];
}

export interface HistoryEntry {
  run_id: string;
  log: string;
  folder: string;
  time: string;
  outcome: string;
  plan?: string;
  failed_step?: string | null;
  duration_s?: number | null;
  qc_passed?: boolean | null;
  scenario?: string | null;
  reason?: string;
}

export interface Health {
  ok: boolean;
  mode: string;
  busy: boolean;
  simulated: boolean;
  version: string;
  assistant: boolean;
}

export interface RunOptions {
  plan: string;
  faults: string[];
  arm: "mujoco" | "fake";
  ot2: "sim" | "fake";
  step_timeout_s?: number | null;
  speed?: number;
  /** the MuJoCo arm's pace as a multiple of real time (null: as fast as the computer can) */
  arm_speed?: number | null;
  /** the MuJoCo bench: with or without the centrifuge in the physics (auto: from the plan) */
  setup?: "auto" | "standard" | "centrifuge";
}

export type ServerMessage =
  | { type: "hello"; mode: string; busy: boolean; run: RunView | null; simulated: true; bench?: BenchHello | null }
  | { type: "event"; event: RunEvent | null; run: RunView }
  | { type: "run_finished"; run: RunView | null }
  | BenchMessage;

export interface AssistantStatus {
  available: boolean;
  model: string;
  reason: string;
  env_var: string;
}

export interface DraftIssue {
  level: "error" | "warning";
  where: string;
  message: string;
}

export interface DraftPlan {
  name: string;
  description: string;
  labware: { slot: number; load_name: string; label: string }[];
  pipette: string;
  mount: string;
  transfers: { source_slot: number; source_well: string; dest_wells: string[]; volume_ul: number; new_tip: string }[];
  read: { wavelength_nm: number; tolerance_pct: number } | null;
  assumptions: string[];
}

export interface DraftView {
  draft_id: string;
  source: "model" | "edited";
  draft: DraftPlan;
  issues: DraftIssue[];
  ok: boolean;
  approved: { plan: string; plan_file: string; protocol_file: string } | null;
  files?: { plan: string; protocol: string };
  plan_yaml?: string;
  protocol?: string;
}

export interface Approved {
  plan: string;
  plan_file: string;
  protocol_file: string;
  started: false;
  note: string;
}
