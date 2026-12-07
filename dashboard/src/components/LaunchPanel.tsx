import { useMemo, useState } from "react";
import { faultString, faultTargets, needsShortTimeout } from "../logic.ts";
import type { FaultMenu, PlanInfo, RunOptions } from "../types.ts";

interface Props {
  plans: PlanInfo[];
  menu: FaultMenu | null;
  busy: boolean;
  onLaunch: (opts: RunOptions) => Promise<void>;
}

export function LaunchPanel({ plans, menu, busy, onLaunch }: Props) {
  const valid = plans.filter((p) => p.valid);
  const [planId, setPlanId] = useState<string>("");
  const [arm, setArm] = useState<RunOptions["arm"]>("mujoco");
  const [ot2, setOt2] = useState<RunOptions["ot2"]>("sim");
  const [faults, setFaults] = useState<string[]>([]);
  const [target, setTarget] = useState("");
  const [kind, setKind] = useState("");
  const [times, setTimes] = useState(1);
  const [timeout, setTimeoutS] = useState("");
  const [sending, setSending] = useState(false);

  const plan = valid.find((p) => p.id === planId) ?? valid.find((p) => p.id === "water_run") ?? valid[0];
  const targets = useMemo(() => (plan && menu ? faultTargets(plan, menu, ot2) : []), [plan, menu, ot2]);
  const chosen = targets.find((t) => t.target === target && !t.disabled);
  const kindText = (k: string) =>
    [...(menu?.step_faults ?? []), ...(menu?.machine_faults ?? [])].find((f) => f.kind === k)?.text ?? "";

  if (!plan) {
    return (
      <section className="panel">
        <h2>Launch</h2>
        <p className="muted">No valid plans found in plans/.</p>
      </section>
    );
  }

  const addFault = () => {
    if (!chosen || !kind) return;
    const f = faultString(chosen.target, kind, times);
    if (!faults.includes(f)) setFaults([...faults, f]);
    setKind("");
    setTimes(1);
  };

  const launch = async () => {
    setSending(true);
    try {
      const t = Number(timeout);
      await onLaunch({
        plan: plan.id,
        faults,
        arm,
        ot2,
        step_timeout_s: timeout.trim() && t > 0 ? t : null,
      });
    } finally {
      setSending(false);
    }
  };

  // A fault on the OT-2 needs the stand-in: drop faults that no longer fit when the OT-2 changes.
  const changeOt2 = (v: RunOptions["ot2"]) => {
    setOt2(v);
    if (v === "sim" && plan.steps) {
      const ot2Targets = new Set(["ot2", ...plan.steps.filter((s) => s.machine === "ot2").map((s) => s.id)]);
      setFaults(faults.filter((f) => !ot2Targets.has(f.split(":")[0])));
    }
  };

  return (
    <section className="panel" aria-label="Launch a run">
      <h2>Launch</h2>
      <label className="field">
        <span>Plan</span>
        <select value={plan.id} onChange={(e) => { setPlanId(e.target.value); setFaults([]); setTarget(""); }}>
          {valid.map((p) => (
            <option key={p.id} value={p.id}>{p.name ?? p.id}</option>
          ))}
        </select>
      </label>
      {plan.description && <p className="muted small">{plan.description}</p>}
      <ol className="plan-steps">
        {(plan.steps ?? []).map((s) => (
          <li key={s.id}>
            <code>{s.id}</code> <span className="muted">{s.machine}</span>
          </li>
        ))}
      </ol>
      {plans.filter((p) => !p.valid).map((p) => (
        <p key={p.id} className="warn small">{p.file} can't be used: {p.error}</p>
      ))}

      <div className="row">
        <label className="field">
          <span>Arm</span>
          <select value={arm} onChange={(e) => setArm(e.target.value as RunOptions["arm"])}>
            <option value="mujoco">MuJoCo physics</option>
            <option value="fake">stand-in (no physics)</option>
          </select>
        </label>
        <label className="field">
          <span>OT-2</span>
          <select value={ot2} onChange={(e) => changeOt2(e.target.value as RunOptions["ot2"])}>
            <option value="sim">Opentrons simulator</option>
            <option value="fake">stand-in</option>
          </select>
        </label>
      </div>

      <fieldset className="faults">
        <legend>Faults to inject (optional)</legend>
        <div className="row">
          <select aria-label="Where" value={target} onChange={(e) => { setTarget(e.target.value); setKind(""); }}>
            <option value="">where…</option>
            {targets.map((t) => (
              <option key={t.target} value={t.target} disabled={Boolean(t.disabled)} title={t.disabled ?? ""}>
                {t.label}{t.disabled ? " (stand-in OT-2 only)" : ""}
              </option>
            ))}
          </select>
          <select aria-label="What" value={kind} onChange={(e) => setKind(e.target.value)} disabled={!chosen}>
            <option value="">what…</option>
            {(chosen?.kinds ?? []).map((k) => (
              <option key={k} value={k}>{k}</option>
            ))}
          </select>
          <input aria-label="Times" type="number" min={1} max={9} value={times}
                 onChange={(e) => setTimes(Math.max(1, Number(e.target.value) || 1))} className="times" />
          <button type="button" onClick={addFault} disabled={!chosen || !kind}>Add</button>
        </div>
        {kind && <p className="muted small">{kindText(kind)}</p>}
        {faults.length > 0 && (
          <ul className="chips">
            {faults.map((f) => (
              <li key={f}>
                <code>{f}</code>
                <button type="button" aria-label={`Remove ${f}`} onClick={() => setFaults(faults.filter((x) => x !== f))}>×</button>
              </li>
            ))}
          </ul>
        )}
      </fieldset>

      <label className="field">
        <span>Step timeout, seconds (optional, replaces every step's)</span>
        <input type="number" min={1} max={600} value={timeout} placeholder="the plan's own"
               onChange={(e) => setTimeoutS(e.target.value)} />
      </label>
      {needsShortTimeout(faults) && !timeout && (
        <p className="muted small">A hang lasts until the step's timeout. Set a short one (e.g. 5) to see it sooner,
          or abort the run.</p>
      )}

      <button type="button" className="primary" onClick={launch} disabled={busy || sending}>
        {busy ? "A run is going" : sending ? "Starting…" : "Launch run"}
      </button>
    </section>
  );
}
