// Pure logic, no React: which faults can go where, and how pushed updates change
// what the dashboard shows. Tested with `npm test` (tests/logic.test.mjs).

import type { FaultMenu, PlanInfo, RunEvent, RunView, ServerMessage } from "./types.ts";

export const EVENT_LIMIT = 200;

// ---- faults -------------------------------------------------------------------------

export interface FaultTarget {
  target: string; // a step id or a machine name
  label: string;
  kinds: string[]; // the fault kinds this target can take
  disabled: string | null; // why it can't take faults right now, or null
}

/** The places a fault can go in this plan, with the kinds each takes (the same rules
 *  as benchpilot/faults.py: validate_faults and check_faults_for_run). */
export function faultTargets(plan: PlanInfo, menu: FaultMenu, ot2: string): FaultTarget[] {
  const steps = plan.steps ?? [];
  const stepKinds = menu.step_faults.map((f) => f.kind);
  const machineKinds = menu.machine_faults.map((f) => f.kind);
  const ot2Note = ot2 === "sim" ? "Opentrons' simulator can't take faults: pick the stand-in OT-2" : null;
  const out: FaultTarget[] = [];
  for (const s of steps.slice(1)) {
    // the first step is preflight, which can't take step faults
    out.push({
      target: s.id,
      label: `step ${s.id} (${s.machine})`,
      kinds: stepKinds.filter((k) => k !== "drop_plate" || s.action === "move_plate"),
      disabled: s.machine === "ot2" ? ot2Note : null,
    });
  }
  for (const m of plan.machines ?? []) {
    out.push({ target: m, label: `machine ${m}`, kinds: machineKinds, disabled: m === "ot2" ? ot2Note : null });
  }
  return out;
}

export function faultString(target: string, kind: string, times: number): string {
  return `${target}:${kind}` + (times > 1 ? `:${times}` : "");
}

/** A hang waits for the step's timeout (often a minute or more). */
export function needsShortTimeout(faults: string[]): boolean {
  return faults.some((f) => f.split(":")[1] === "hang");
}

// ---- live updates --------------------------------------------------------------------

export interface LiveState {
  connected: boolean;
  mode: string | null;
  busy: boolean;
  run: RunView | null; // the current run, or the last one this server ran
  events: RunEvent[]; // its recent events, oldest first
}

export const initialLive: LiveState = { connected: false, mode: null, busy: false, run: null, events: [] };

export type LiveAction =
  | { type: "connected"; connected: boolean }
  | { type: "message"; message: ServerMessage }
  | { type: "started"; run: RunView };

export function liveReducer(state: LiveState, action: LiveAction): LiveState {
  switch (action.type) {
    case "connected":
      return { ...state, connected: action.connected };
    case "started":
      return adopt(state, action.run, true);
    case "message": {
      const m = action.message;
      if (m.type === "hello") {
        return { ...state, connected: true, mode: m.mode, busy: m.busy, run: m.run, events: m.run?.events ?? [] };
      }
      if (m.type === "event") {
        const next = adopt(state, m.run, !m.run.finished);
        if (m.event) {
          const events = [...next.events, m.event];
          next.events = events.length > EVENT_LIMIT ? events.slice(events.length - EVENT_LIMIT) : events;
        }
        return next;
      }
      if (m.type === "run_finished") {
        return m.run ? { ...adopt(state, m.run, false), busy: false } : { ...state, busy: false };
      }
      return state;
    }
  }
}

/** Take a newer picture of a run; a new run id starts a fresh event list. */
function adopt(state: LiveState, run: RunView, busy: boolean): LiveState {
  const same = state.run?.run_id === run.run_id;
  const events = same ? state.events : run.events ?? [];
  // A late update must never move a run back from finished (updates can cross).
  if (same && state.run?.finished && !run.finished) return state;
  return { ...state, run: { ...run, events: undefined }, events, busy };
}

// ---- formatting ----------------------------------------------------------------------

export function seconds(s: number | null | undefined, digits = 1): string {
  if (s === null || s === undefined || Number.isNaN(s)) return "";
  return s < 60 ? `${s.toFixed(digits)} s` : `${Math.floor(s / 60)} min ${Math.round(s % 60)} s`;
}

export function stateTone(state: string): "good" | "bad" | "busy" | "idle" {
  if (state === "DONE") return "good";
  if (state === "FAILED" || state === "SAFE_STOP") return "bad";
  if (state === "PREFLIGHT" || state === "RUNNING") return "busy";
  return "idle";
}

/** One line for a log event in the run's event list. */
export function describeEvent(e: RunEvent): string {
  const step = e.step_id ? ` ${e.step_id}` : "";
  switch (e.event) {
    case "run_started":
      return `run started${Array.isArray(e.faults) && e.faults.length ? `, faults injected: ${e.faults.join(", ")}` : ""}`;
    case "state_changed":
      return `state ${String(e.from_state ?? "")} → ${String(e.to_state ?? "")}`;
    case "step_started":
      return `step${step} started`;
    case "step_ok":
      return `step${step} ok${typeof e.duration_s === "number" ? ` in ${seconds(e.duration_s, 2)}` : ""}`;
    case "step_failed":
      return `step${step} failed: ${String(e.error ?? e.error_code ?? "")}`;
    case "step_timeout":
      return `step${step} timed out after ${String(e.timeout_s ?? "?")} s`;
    case "step_retry":
      return `step${step} retry ${String(e.attempt ?? "")}: ${String(e.error ?? "")}`;
    case "retry_refused":
      return `step${step} not retried: ${String(e.reason ?? "")}`;
    case "status_retry":
      return `${String(e.machine ?? "machine")} says ${String(e.seen ?? "BUSY")}, asking again`;
    case "abort_requested":
      return `abort requested: ${String(e.reason ?? "")}`;
    case "abort_sent":
      return `abort sent to ${String(e.machine ?? "")}`;
    case "abort_timeout":
      return `${String(e.machine ?? "")} did not answer the abort`;
    case "abort_error":
      return `abort of ${String(e.machine ?? "")} failed: ${String(e.error ?? "")}`;
    case "qc_result":
      return `QC ${e.passed ? "passed" : "failed"}`;
    case "run_done":
      return "run DONE";
    case "run_failed":
      return `run FAILED: ${String(e.failure_category ?? "")}`;
    default:
      return e.event;
  }
}

/** The approve button works only for a draft with no errors that hasn't been saved,
 *  once the person has ticked that they read it. */
export function canApprove(result: { ok: boolean; approved: unknown } | null, ticked: boolean, saved: boolean): boolean {
  return !!result && result.ok && !result.approved && !saved && ticked;
}
