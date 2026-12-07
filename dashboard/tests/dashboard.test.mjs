// The dashboard's tests: `npm test`. They replay what the real API pushed
// (fixtures/, recorded by scripts/record_dashboard_fixtures.py) through the same
// reducer the page uses, and render the panels to HTML. No browser needed.
// Every number in the fixtures is a simulation number.

import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";

const d = await import("../.test-build/render.js");
const fixture = (name) => JSON.parse(readFileSync(new URL(`./fixtures/${name}`, import.meta.url), "utf8"));
const plans = fixture("plans.json");
const menu = fixture("faults.json");
const water = plans.find((p) => p.id === "water_run");

function replay(messages, upTo = messages.length) {
  let s = d.initialLive;
  for (const m of messages.slice(0, upTo)) s = d.liveReducer(s, { type: "message", message: m });
  return s;
}

test("a run that ends DONE: every step ok, live updates in order", () => {
  const msgs = fixture("ws_done.json");
  const s = replay(msgs);
  assert.equal(s.run.state, "DONE");
  assert.equal(s.busy, false);
  assert.ok(s.run.steps.every((x) => x.status === "ok"));
  const html = d.renderRun(s.run, s.events, menu.categories);
  assert.match(html, /All steps completed, QC passed/);
  assert.doesNotMatch(html, /role="alert"/);
});

test("steps update live: a step shows running, then ok", () => {
  const msgs = fixture("ws_done.json");
  const i = msgs.findIndex((m) => m.type === "event" && m.event?.event === "step_started" && m.event.step_id === "ot2_run_protocol");
  assert.ok(i > 0);
  let s = replay(msgs, i + 1);
  assert.equal(s.busy, true);
  assert.equal(s.run.current_step, "ot2_run_protocol");
  const step = s.run.steps.find((x) => x.id === "ot2_run_protocol");
  assert.equal(step.status, "running");
  assert.equal(s.run.machines.ot2.state, "BUSY");
  assert.equal(s.run.steps.find((x) => x.id === "arm_hotel_to_ot2").status, "ok");
  const html = d.renderRun(s.run, s.events, menu.categories);
  assert.match(html, /class="st-running current" data-testid="step-ot2_run_protocol"/);
  assert.match(html, />Abort</);
});

test("an injected drop_plate shows PLATE_DROPPED the moment the run stops", () => {
  const msgs = fixture("ws_plate_dropped.json");
  // the hello still carries the previous run; a new run id starts a fresh event list
  const hello = replay(msgs, 1);
  assert.equal(hello.run.state, "DONE");
  const first = replay(msgs, 2);
  assert.notEqual(first.run.run_id, hello.run.run_id);
  assert.ok(first.events.length <= 2);

  const failedAt = msgs.findIndex((m) => m.type === "event" && m.event?.event === "run_failed");
  const s = replay(msgs, failedAt + 1);
  assert.equal(s.run.failure_category, "PLATE_DROPPED");
  assert.equal(s.run.failed_step, "arm_ot2_to_reader");
  const html = d.renderRun(s.run, s.events, menu.categories);
  assert.match(html, /<strong>PLATE_DROPPED<\/strong>/);
  assert.match(html, /the arm lost the plate/);
  assert.match(html, /Faults injected on purpose/);
  assert.match(html, /data-testid="step-arm_ot2_to_reader"/);
  // steps after the failure never ran
  assert.equal(s.run.steps.find((x) => x.id === "reader_read").status, "skipped");
  assert.match(html, /run FAILED: PLATE_DROPPED/);
});

test("a late update never moves a finished run back", () => {
  const msgs = fixture("ws_plate_dropped.json");
  const s = replay(msgs);
  const stale = msgs.find((m) => m.type === "event" && !m.run.finished && m.run.run_id === s.run.run_id);
  const after = d.liveReducer(s, { type: "message", message: stale });
  assert.equal(after.run.state, "FAILED");
});

test("fault picker follows the same rules as the API", () => {
  const sim = d.faultTargets(water, menu, "sim");
  const byTarget = Object.fromEntries(sim.map((t) => [t.target, t]));
  assert.equal(byTarget.preflight, undefined); // preflight takes no step faults
  assert.ok(byTarget.arm_ot2_to_reader.kinds.includes("drop_plate"));
  assert.ok(!byTarget.reader_read.kinds.includes("drop_plate")); // not a plate move
  assert.ok(byTarget.ot2_run_protocol.disabled); // Opentrons' simulator takes no faults
  assert.ok(byTarget.ot2.disabled);
  assert.equal(byTarget.reader.disabled, null);
  const fake = d.faultTargets(water, menu, "fake");
  assert.ok(fake.every((t) => t.disabled === null));
  assert.equal(d.faultString("reader_read", "transient", 2), "reader_read:transient:2");
  assert.equal(d.faultString("arm", "connect_fail", 1), "arm:connect_fail");
  assert.ok(d.needsShortTimeout(["arm_ot2_to_reader:hang"]));
});

test("launch panel lists the plans and is locked while a run is going", () => {
  const html = d.renderLaunch(plans, menu, false);
  assert.match(html, /Launch run/);
  assert.match(html, /arm_ot2_to_reader/);
  assert.match(d.renderLaunch(plans, menu, true), /disabled="">A run is going/);
});

test("API errors read plainly", () => {
  assert.equal(d.errorMessage({ detail: { error: "busy", message: "run x is still going" } }, 409), "run x is still going");
  assert.equal(d.errorMessage({ detail: [{ loc: ["body", "arm"], msg: "Input should be 'mujoco' or 'fake'" }] }, 422),
    "arm: Input should be 'mujoco' or 'fake'");
  assert.equal(d.errorMessage(null, 500), "the API answered 500");
});

test("every event in a real run has a readable line", () => {
  for (const name of ["ws_done.json", "ws_plate_dropped.json"]) {
    for (const m of fixture(name)) {
      if (m.type === "event" && m.event) {
        const line = d.describeEvent(m.event);
        assert.ok(line && !line.includes("undefined"), `${m.event.event}: ${line}`);
      }
    }
  }
});

test("plan assistant: a draft with an impossible volume shows the error and can't be approved", () => {
  const bad = fixture("draft_too_much.json");
  assert.equal(bad.ok, false);
  const html = d.renderDraft(bad);
  assert.match(html, /data-testid="draft-errors"/);
  assert.match(html, /impossible volume: 500 uL into each well, but a well of corning_96_wellplate_360ul_flat holds at most 360 uL/);
  assert.equal(d.canApprove(bad, true, false), false);

  const good = fixture("draft_ok.json");
  assert.match(d.renderDraft(good), /no errors/);
  assert.doesNotMatch(d.renderDraft(good), /draft-errors/);
  assert.equal(d.canApprove(good, false, false), false); // not ticked yet
  assert.equal(d.canApprove(good, true, false), true);
  assert.equal(d.canApprove(good, true, true), false); // already saved
  assert.equal(d.canApprove({ ...good, approved: { plan: "x" } }, true, false), false);
});
