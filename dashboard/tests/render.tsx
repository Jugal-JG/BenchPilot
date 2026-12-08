// Built by `npm test` (vite build --ssr) into .test-build/render.js, so plain
// `node --test` can render the dashboard's panels to HTML without a browser.

import { renderToStaticMarkup } from "react-dom/server";
import { BenchFeed } from "../src/bench3d.ts";
import type { Setup } from "../src/bench3d.ts";
import { DraftSummary } from "../src/components/AssistantPanel.tsx";
import { BenchView } from "../src/components/BenchView.tsx";
import { LaunchPanel } from "../src/components/LaunchPanel.tsx";
import { RunPanel } from "../src/components/RunPanel.tsx";
import type { DraftView, FaultMenu, PlanInfo, RunEvent, RunView } from "../src/types.ts";

export * from "../src/logic.ts";
export * from "../src/bench3d.ts";
export { errorMessage } from "../src/api.ts";

export function renderRun(run: RunView | null, events: RunEvent[], categories: Record<string, string>, live = true) {
  return renderToStaticMarkup(
    <RunPanel run={run} events={events} live={live} categories={categories} onAbort={() => undefined} />,
  );
}

export function renderLaunch(plans: PlanInfo[], menu: FaultMenu, busy: boolean) {
  return renderToStaticMarkup(<LaunchPanel plans={plans} menu={menu} busy={busy} onLaunch={async () => undefined} />);
}

export function renderDraft(result: DraftView) {
  return renderToStaticMarkup(<DraftSummary result={result} />);
}

export function renderBench(setup: Setup, replayRunId: string | null = null) {
  return renderToStaticMarkup(
    <BenchView feed={new BenchFeed()} replayRunId={replayRunId} liveRunId={null} liveFinished={false} idleSetup={setup} />,
  );
}
