import { describeEvent, seconds, stateTone } from "../logic.ts";
import type { RunEvent, RunView, StepStatus } from "../types.ts";

const STATUS_TEXT: Record<StepStatus, string> = {
  pending: "waiting",
  running: "running",
  retrying: "retrying",
  ok: "ok",
  failed: "failed",
  timeout: "timed out",
  aborted: "aborted",
  skipped: "not run",
};

interface Props {
  run: RunView | null;
  events: RunEvent[];
  live: boolean;
  categories: Record<string, string>;
  onAbort?: () => void;
  aborting?: boolean;
  onBackToLive?: () => void;
}

export function RunPanel({ run, events, live, categories, onAbort, aborting, onBackToLive }: Props) {
  if (!run) {
    return (
      <section className="panel run" aria-label="Run">
        <h2>Run</h2>
        <p className="muted">No run yet. Pick a plan and launch one.</p>
      </section>
    );
  }
  const tone = stateTone(run.state);
  const going = live && !run.finished;
  return (
    <section className="panel run" aria-label="Run">
      <div className="run-head">
        <div>
          <h2>
            {run.plan ?? "run"} <span className={`badge ${tone}`} data-testid="run-state">{run.state}</span>
          </h2>
          <p className="muted small">
            <code>{run.run_id}</code> · {run.mode === "ros" ? "over ROS 2" : run.mode === "plain" ? "plain Python" : run.mode}
            {run.duration_s !== null && ` · ${seconds(run.duration_s, 2)} of computer time`}
            {!live && " · from the log"}
          </p>
        </div>
        <div className="run-actions">
          {going && onAbort && (
            <button type="button" className="danger" onClick={onAbort} disabled={aborting || run.abort_requested}>
              {run.abort_requested ? "Aborting…" : "Abort"}
            </button>
          )}
          {!live && onBackToLive && <button type="button" onClick={onBackToLive}>Back to live</button>}
        </div>
      </div>

      {run.faults.length > 0 && (
        <p className="small">Faults injected on purpose: {run.faults.map((f) => <code key={f}>{f}</code>)}</p>
      )}

      {run.failure_category && (
        <div className="failure" role="alert" data-testid="failure">
          <strong>{run.failure_category}</strong>
          <span>{categories[run.failure_category] ?? ""}</span>
          {run.failed_step && <span>at step <code>{run.failed_step}</code></span>}
          {run.message && <span className="small">{run.message}</span>}
          <span className="small">The run safe-stopped: every machine was told to abort.</span>
        </div>
      )}
      {run.state === "DONE" && (
        <div className="done" data-testid="done">
          All steps completed{run.qc ? (run.qc.passed ? ", QC passed" : ", QC FAILED") : ""}.
        </div>
      )}

      <table className="steps">
        <thead>
          <tr><th>Step</th><th>Machine</th><th>Status</th><th>Tries</th><th>Time</th></tr>
        </thead>
        <tbody>
          {run.steps.map((s) => (
            <tr key={s.id} className={`st-${s.status}${run.current_step === s.id ? " current" : ""}`}
                data-testid={`step-${s.id}`}>
              <td>
                <code>{s.id}</code>
                {s.error && <div className="small err">{s.error}</div>}
              </td>
              <td>{s.machine}</td>
              <td><span className={`dot ${s.status}`} />{STATUS_TEXT[s.status] ?? s.status}</td>
              <td>{s.attempts || ""}</td>
              <td className="num">
                {seconds(s.duration_s, 2)}
                {s.sim_seconds !== null && <div className="small muted">{seconds(s.sim_seconds)} sim</div>}
              </td>
            </tr>
          ))}
        </tbody>
      </table>

      <h3>Machines</h3>
      <div className="machines">
        {Object.entries(run.machines).map(([name, m]) => (
          <div key={name} className={`machine m-${m.state.toLowerCase()}`} data-testid={`machine-${name}`}>
            <strong>{name}</strong>
            <span>{m.state}</span>
            {m.detail && <span className="small muted">{m.detail}</span>}
            {m.holding_plate === true && <span className="small warn">holding the plate</span>}
          </div>
        ))}
      </div>

      {run.qc && typeof run.qc.checks === "object" && run.qc.checks && (
        <>
          <h3>QC</h3>
          {Object.entries(run.qc.checks).map(([step, c]) => (
            <p key={step} className="small">
              <code>{step}</code>: {c.passed ? "pass" : "FAIL"}
              {typeof c.mean_ul === "number" && `, mean ${c.mean_ul} µL (expected ${String(c.expected_volume_ul)} µL ± ${String(c.tolerance_pct)}%)`}
              {typeof c.wells_checked === "number" && `, ${c.wells_checked} wells`}
            </p>
          ))}
        </>
      )}

      <h3>Events</h3>
      <ol className="events" data-testid="events">
        {events.slice(-40).reverse().map((e, i) => (
          <li key={`${e.ts ?? ""}-${i}`} className={e.event === "run_failed" ? "err" : ""}>
            <span className="muted">{e.ts ? e.ts.slice(11, 19) : ""}</span> {describeEvent(e)}
          </li>
        ))}
      </ol>
    </section>
  );
}
