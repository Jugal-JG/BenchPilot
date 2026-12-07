import { useEffect, useState } from "react";
import { api, ApiError } from "../api.ts";
import { canApprove } from "../logic.ts";
import type { Approved, AssistantStatus, DraftView } from "../types.ts";

interface Props {
  onSaved: () => void;
}

/** Paste protocol text, get a draft plan, read it, approve it. Approving only saves
 *  the plan; it never starts a run. */
export function AssistantPanel({ onSaved }: Props) {
  const [status, setStatus] = useState<AssistantStatus | null>(null);
  const [text, setText] = useState("");
  const [result, setResult] = useState<DraftView | null>(null);
  const [edit, setEdit] = useState<string | null>(null);
  const [checked, setChecked] = useState(false);
  const [saved, setSaved] = useState<Approved | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [working, setWorking] = useState(false);

  useEffect(() => {
    api.assistant().then(setStatus).catch(() => setStatus(null));
  }, []);

  const run = async (fn: () => Promise<DraftView>) => {
    setWorking(true);
    setError(null);
    setSaved(null);
    setChecked(false);
    try {
      const r = await fn();
      setResult(r);
      setEdit(null);
    } catch (e) {
      setError(e instanceof ApiError ? e.message : String(e));
    } finally {
      setWorking(false);
    }
  };

  const recheck = () => {
    if (edit === null) return;
    let parsed: unknown;
    try {
      parsed = JSON.parse(edit);
    } catch {
      setError("That isn't valid JSON.");
      return;
    }
    void run(() => api.checkDraft(parsed));
  };

  const approve = async () => {
    if (!result) return;
    setWorking(true);
    setError(null);
    try {
      setSaved(await api.approve(result.draft_id));
      onSaved();
    } catch (e) {
      setError(e instanceof ApiError ? e.message : String(e));
    } finally {
      setWorking(false);
    }
  };

  const d = result?.draft;

  return (
    <section className="panel" aria-label="Plan assistant">
      <h2>Plan assistant</h2>
      {status && !status.available && (
        <p className="muted small" data-testid="assistant-off">
          Off: {status.reason}. Set <code>{status.env_var}</code> before starting the API (see the README).
          You can still check a draft by hand below.
        </p>
      )}
      <textarea rows={5} value={text} onChange={(e) => setText(e.target.value)}
                placeholder="Paste a protocol, e.g. “Put 50 uL of dyed water from reservoir channel 1 into every well of a Corning 96-well plate, then check the volumes.”"
                aria-label="Protocol text" />
      <div className="row">
        <button type="button" onClick={() => run(() => api.draft(text))}
                disabled={!status?.available || !text.trim() || working}>
          {working ? "Working…" : "Draft a plan"}
        </button>
        <button type="button" onClick={() => { setResult(null); setEdit(JSON.stringify(EXAMPLE, null, 2)); }}>
          Write one by hand
        </button>
      </div>
      {error && <p className="err small" role="alert">{error}</p>}

      {result && d && (
        <div className="draft" data-testid="draft">
          <DraftSummary result={result} />
          {result.plan_yaml && (
            <details><summary className="small">What would be saved: {result.files?.plan}</summary><pre>{result.plan_yaml}</pre></details>
          )}
          {result.protocol && (
            <details><summary className="small">… and {result.files?.protocol}</summary><pre>{result.protocol}</pre></details>
          )}
          <div className="row">
            <button type="button" onClick={() => setEdit(JSON.stringify(d, null, 2))}>Edit</button>
          </div>
          {result.ok && !saved && (
            <div className="approve">
              <label className="small">
                <input type="checkbox" checked={checked} onChange={(e) => setChecked(e.target.checked)} /> I've read
                this draft and the files it saves
              </label>
              <button type="button" className="primary" onClick={approve} disabled={!canApprove(result, checked, !!saved) || working}>
                Approve and save
              </button>
              <p className="muted small">Saving doesn't start anything: you launch the plan yourself.</p>
            </div>
          )}
          {saved && <p className="done small" data-testid="saved">Saved as {saved.plan_file}. {saved.note}</p>}
        </div>
      )}

      {edit !== null && (
        <div className="draft">
          <textarea rows={14} value={edit} onChange={(e) => setEdit(e.target.value)} aria-label="Draft JSON"
                    className="mono" />
          <div className="row">
            <button type="button" onClick={recheck} disabled={working}>Check this draft</button>
            <button type="button" onClick={() => setEdit(null)}>Cancel</button>
          </div>
        </div>
      )}
    </section>
  );
}

/** What a draft says and what the checker found. Pure, so the tests can render it. */
export function DraftSummary({ result }: { result: DraftView }) {
  const d = result.draft;
  const errors = result.issues.filter((i) => i.level === "error");
  const warnings = result.issues.filter((i) => i.level === "warning");
  return (
    <>
      <p>
        <strong>{d.name}</strong> {result.ok ? <span className="out good">no errors</span>
          : <span className="out bad">{errors.length} error{errors.length > 1 ? "s" : ""}</span>}
        {result.source === "model" && <span className="muted small"> · drafted by the model, not yet checked by you</span>}
      </p>
      <p className="small">{d.description}</p>
      {errors.length > 0 && (
        <ul className="issues err" data-testid="draft-errors">
          {errors.map((i, n) => <li key={n}><code>{i.where}</code> {i.message}</li>)}
        </ul>
      )}
      {warnings.length > 0 && (
        <ul className="issues warn">
          {warnings.map((i, n) => <li key={n}><code>{i.where}</code> {i.message}</li>)}
        </ul>
      )}
      <table className="small">
        <tbody>
          {d.labware.map((l) => (
            <tr key={l.slot}><td>slot {l.slot}</td><td><code>{l.load_name}</code> {l.label}</td></tr>
          ))}
          <tr><td>pipette</td><td><code>{d.pipette}</code> ({d.mount})</td></tr>
          {d.transfers.map((t, n) => (
            <tr key={`t${n}`}>
              <td>transfer {n + 1}</td>
              <td>{t.volume_ul} µL from slot {t.source_slot} {t.source_well} into{" "}
                {t.dest_wells.join(", ") === "all" ? "every well" : t.dest_wells.join(", ")} ({t.new_tip === "always" ? "new tip each well" : "one tip"})</td>
            </tr>
          ))}
          <tr><td>volume check</td><td>{d.read ? `reader at ${d.read.wavelength_nm} nm, ±${d.read.tolerance_pct}%` : "none"}</td></tr>
        </tbody>
      </table>
      {d.assumptions.length > 0 && (
        <div className="small"><span className="muted">The model assumed:</span>
          <ul>{d.assumptions.map((a, n) => <li key={n}>{a}</li>)}</ul>
        </div>
      )}
    </>
  );
}

const EXAMPLE = {
  name: "my_plan",
  description: "100 uL of dyed water into every well, then a volume check.",
  labware: [
    { slot: 1, load_name: "corning_96_wellplate_360ul_flat", label: "assay plate" },
    { slot: 2, load_name: "opentrons_96_tiprack_300ul", label: "" },
    { slot: 3, load_name: "nest_12_reservoir_15ml", label: "water + dye" },
  ],
  pipette: "p300_single_gen2",
  mount: "left",
  transfers: [{ source_slot: 3, source_well: "A1", dest_wells: ["all"], volume_ul: 100, new_tip: "once" }],
  read: { wavelength_nm: 600, tolerance_pct: 5 },
  assumptions: [],
};
