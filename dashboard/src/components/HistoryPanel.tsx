import { seconds } from "../logic.ts";
import type { HistoryEntry } from "../types.ts";

interface Props {
  history: HistoryEntry[];
  selected: string | null;
  onOpen: (runId: string) => void;
  onRefresh: () => void;
}

export function HistoryPanel({ history, selected, onOpen, onRefresh }: Props) {
  return (
    <section className="panel" aria-label="Run history">
      <div className="run-head">
        <h2>History</h2>
        <button type="button" onClick={onRefresh}>Refresh</button>
      </div>
      {history.length === 0 ? (
        <p className="muted">No runs logged yet.</p>
      ) : (
        <table className="history">
          <thead>
            <tr><th>When</th><th>Plan</th><th>Outcome</th><th>Time</th></tr>
          </thead>
          <tbody>
            {history.map((h) => (
              <tr key={h.log} className={h.run_id === selected ? "current" : ""}>
                <td>
                  <button type="button" className="link" onClick={() => onOpen(h.run_id)} title={h.log}>
                    {h.time.slice(5, 16).replace("T", " ")}
                  </button>
                </td>
                <td>{h.plan ?? ""}{h.folder ? <div className="small muted">{h.folder}</div> : null}</td>
                <td>
                  <span className={`out ${h.outcome === "DONE" ? "good" : h.outcome === "RUNNING" ? "busy" : "bad"}`}>
                    {h.outcome}
                  </span>
                  {h.failed_step && <div className="small muted">at {h.failed_step}</div>}
                </td>
                <td className="num">{seconds(h.duration_s, 1)}</td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
    </section>
  );
}
