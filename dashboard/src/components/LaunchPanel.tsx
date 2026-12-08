import { useEffect, useMemo, useState } from "react";
import { setupForPlan } from "../bench3d.ts";
import type { Setup } from "../bench3d.ts";
import { faultString, faultTargets, needsShortTimeout } from "../logic.ts";
import type { FaultMenu, PlanInfo, RunOptions } from "../types.ts";

interface Props {
  plans: PlanInfo[];
  menu: FaultMenu | null;
  busy: boolean;
  onLaunch: (opts: RunOptions) => Promise<void>;
  /** The bench the picked plan would run on (for the 3D view before the run starts). */
  onBench?: (setup: Setup) => void;
}

/** The MuJoCo arm's pace: real time lets you follow it in the 3D view. */
const PACES: { value: string; label: string }[] = [
  { value: "1", label: "real time (watch it in 3D)" },
  { value: "5", label: "5× real time" },
  { value: "", label: "as fast as the computer can" },
];

export function LaunchPanel({ plans, menu, busy, onLaunch, onBench }: Props) {
  const valid = plans.filter((p) => p.valid);
  const [planId, setPlanId] = useState<string>("");
  const [arm, setArm] = useState<RunOptions["arm"]>("mujoco");
  const [ot2, setOt2] = useState<RunOptions["ot2"]>("sim");
  const [pace, setPace] = useState("1");
  const [setupChoice, setSetupChoice] = useState<"auto" | Setup>("auto");
  const [faults, setFaults] = useState<string[]>([]);
  const [target, setTarget] = useState("");
  const [kind, setKind] = useState("");
  const [times, setTimes] = useState(1);
  const [timeout, setTimeoutS] = useState("");
  const [sending, setSending] = useState(false);

  const plan = valid.find((p) => p.id === planId) ?? valid.find((p) => p.id === "water_run") ?? valid[0];
  const targets = useMemo(() => (plan && menu ? faultTargets(plan, menu, ot2) : []), [plan, menu, ot2]);
  const chosen = targets.find((t) => t.target === target && !t.disabled);
  const bench: Setup = arm === "mujoco" ? setupForPlan(plan?.machines, setupChoice) : "standard";
  useEffect(() => {
    onBench?.(bench);
  }, [bench, onBench]);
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
        ...(arm === "mujoco" ? { arm_speed: pace ? Number(pace) : null, setup: setupChoice } : {}),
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
      {arm === "mujoco" && (
        <div className="row">
          <label className="field">
            <span>Bench</span>
            <select value={setupChoice} onChange={(e) => setSetupChoice(e.target.value as "auto" | Setup)}
                    data-testid="bench-setup">
              <option value="auto">from the plan ({setupForPlan(plan.machines, "auto") === "centrifuge" ? "with centrifuge" : "standard"})</option>
              <option value="standard">standard: hotel, OT-2, reader</option>
              <option value="centrifuge">with the centrifuge in the physics</option>
            </select>
          </label>
          <label className="field">
            <span>Arm pace</span>
            <select value={pace} onChange={(e) => setPace(e.target.value)} data-testid="arm-pace">
              {PACES.map((p) => <option key={p.value} value={p.value}>{p.label}</option>)}
            </select>
          </label>
        </div>
      )}
      {arm === "mujoco" && bench === "standard" && (plan.machines ?? []).includes("centrifuge") && (
        <p className="muted small">On the standard bench the centrifuge is a mock beside the physics, and the
          MuJoCo arm can't reach it: the run stops in preflight. Pick the bench with the centrifuge.</p>
      )}
      {arm === "mujoco" && bench === "centrifuge" && (
        <p className="muted small">The centrifuge's rotor and lid move in the physics, and the arm slides on a rail
          to reach it. The water in the wells is not simulated.</p>
      )}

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
