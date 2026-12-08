import { useCallback, useEffect, useState } from "react";
import { api, ApiError } from "./api.ts";
import { BenchFeed } from "./bench3d.ts";
import type { Setup } from "./bench3d.ts";
import { AssistantPanel } from "./components/AssistantPanel.tsx";
import { BenchView } from "./components/BenchView.tsx";
import { HistoryPanel } from "./components/HistoryPanel.tsx";
import { LaunchPanel } from "./components/LaunchPanel.tsx";
import { RunPanel } from "./components/RunPanel.tsx";
import type { FaultMenu, HistoryEntry, PlanInfo, RunOptions, RunView } from "./types.ts";
import { useLive } from "./useLive.ts";

export function App() {
  const [feed] = useState(() => new BenchFeed());
  const [live, dispatch] = useLive(feed);
  const [idleSetup, setIdleSetup] = useState<Setup>("standard");
  const [plans, setPlans] = useState<PlanInfo[]>([]);
  const [menu, setMenu] = useState<FaultMenu | null>(null);
  const [history, setHistory] = useState<HistoryEntry[]>([]);
  const [past, setPast] = useState<RunView | null>(null); // a run opened from the history
  const [error, setError] = useState<string | null>(null);
  const [aborting, setAborting] = useState(false);

  const refreshHistory = useCallback(() => {
    api.history().then(setHistory).catch(() => undefined);
  }, []);

  const refreshPlans = useCallback(() => {
    api.plans().then(setPlans).catch((e: Error) => setError(`Can't read the plans: ${e.message}`));
  }, []);

  useEffect(() => {
    refreshPlans();
    api.faults().then(setMenu).catch(() => undefined);
    refreshHistory();
  }, [refreshHistory, refreshPlans]);

  // A run that just finished goes to the top of the history.
  const finishedId = live.run?.finished ? live.run.run_id : null;
  useEffect(() => {
    if (finishedId) refreshHistory();
  }, [finishedId, refreshHistory]);

  const launch = async (opts: RunOptions) => {
    setError(null);
    setPast(null);
    try {
      const run = await api.start(opts);
      dispatch({ type: "started", run });
      refreshHistory();
    } catch (e) {
      setError(e instanceof ApiError ? e.message : String(e));
    }
  };

  const abort = async () => {
    setAborting(true);
    try {
      await api.abort();
    } catch (e) {
      setError(e instanceof ApiError ? e.message : String(e));
    } finally {
      setAborting(false);
    }
  };

  const open = async (runId: string) => {
    if (runId === live.run?.run_id) return setPast(null);
    try {
      setPast(await api.run(runId));
    } catch (e) {
      setError(e instanceof ApiError ? e.message : String(e));
    }
  };

  return (
    <div className="app">
      <div className="sim-banner" role="note">
        SIMULATION ONLY: every number on this page is a simulation number. No real machines are connected.
      </div>
      <header>
        <h1>BenchPilot</h1>
        <span className="chip">{live.mode === "ros" ? "over ROS 2" : live.mode === "plain" ? "plain Python" : "…"}</span>
        <span className={`chip ${live.connected ? "ok" : "off"}`} data-testid="connection">
          {live.connected ? "live" : "reconnecting…"}
        </span>
        {live.busy && <span className="chip busy">run going</span>}
      </header>
      {error && (
        <div className="error-bar" role="alert">
          {error} <button type="button" className="link" onClick={() => setError(null)}>dismiss</button>
        </div>
      )}
      <main>
        <div className="col-left">
          <LaunchPanel plans={plans} menu={menu} busy={live.busy} onLaunch={launch} onBench={setIdleSetup} />
          <AssistantPanel onSaved={refreshPlans} />
          <HistoryPanel history={history} selected={past?.run_id ?? live.run?.run_id ?? null}
                        onOpen={open} onRefresh={refreshHistory} />
        </div>
        <div className="col-main side-by-side">
          {past ? (
            <RunPanel run={past} events={past.events ?? []} live={false} categories={menu?.categories ?? {}}
                      onBackToLive={() => setPast(null)} />
          ) : (
            <RunPanel run={live.run} events={live.events} live categories={menu?.categories ?? {}}
                      onAbort={abort} aborting={aborting} />
          )}
          <BenchView feed={feed} replayRunId={past?.run_id ?? null} liveRunId={live.run?.run_id ?? null}
                     liveFinished={Boolean(live.run?.finished)} idleSetup={idleSetup} />
        </div>
      </main>
      <footer className="muted small">
        Runs on this computer only. The 3D view is drawn in this page from the MuJoCo physics; the separate MuJoCo
        window still works too: <code>python -m benchpilot.sim view</code>.
      </footer>
    </div>
  );
}
