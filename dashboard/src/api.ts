// Calls to the BenchPilot API on this computer (same address the page came from).

import type { Recording, SceneData, Setup } from "./bench3d.ts";
import type {
  Approved, AssistantStatus, DraftView, FaultMenu, Health, HistoryEntry, PlanInfo, RunOptions, RunView,
} from "./types.ts";

export class ApiError extends Error {
  status: number;
  constructor(status: number, message: string) {
    super(message);
    this.status = status;
  }
}

async function call<T>(method: string, path: string, body?: unknown): Promise<T> {
  const res = await fetch(path, {
    method,
    headers: body === undefined ? undefined : { "Content-Type": "application/json" },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  const text = await res.text();
  const data: unknown = text ? JSON.parse(text) : null;
  if (!res.ok) throw new ApiError(res.status, errorMessage(data, res.status));
  return data as T;
}

/** FastAPI errors come as {detail: {message}} (ours), {detail: "text"} or {detail: [{msg, loc}]} (bad input). */
export function errorMessage(data: unknown, status: number): string {
  const detail = (data as { detail?: unknown } | null)?.detail;
  if (typeof detail === "string") return detail;
  if (detail && typeof detail === "object" && "message" in detail) return String((detail as { message: unknown }).message);
  if (Array.isArray(detail)) {
    return detail
      .map((d: { loc?: unknown[]; msg?: string }) => `${(d.loc ?? []).slice(1).join(".")}: ${d.msg ?? ""}`)
      .join("; ");
  }
  return `the API answered ${status}`;
}

export const api = {
  health: () => call<Health>("GET", "/api/health"),
  plans: () => call<PlanInfo[]>("GET", "/api/plans"),
  faults: () => call<FaultMenu>("GET", "/api/faults"),
  history: (limit = 30) => call<HistoryEntry[]>("GET", `/api/runs?limit=${limit}`),
  run: (runId: string) => call<RunView>("GET", `/api/runs/${encodeURIComponent(runId)}`),
  start: (opts: RunOptions) => call<RunView>("POST", "/api/runs", opts),
  abort: () => call<{ accepted: boolean }>("POST", "/api/runs/current/abort"),
  scene: (setup: Setup) => call<SceneData>("GET", `/api/sim/scene?setup=${encodeURIComponent(setup)}`),
  motion: (runId: string) => call<Recording>("GET", `/api/runs/${encodeURIComponent(runId)}/motion`),
  assistant: () => call<AssistantStatus>("GET", "/api/assistant"),
  draft: (text: string) => call<DraftView>("POST", "/api/assistant/drafts", { text }),
  checkDraft: (draft: unknown) => call<DraftView>("POST", "/api/assistant/check", { draft }),
  approve: (draftId: string) =>
    call<Approved>("POST", `/api/assistant/drafts/${encodeURIComponent(draftId)}/approve`, { approve: true }),
};

export function socketUrl(): string {
  const proto = window.location.protocol === "https:" ? "wss" : "ws";
  return `${proto}://${window.location.host}/api/ws`;
}
