// The 3D bench view's logic (src/bench3d.ts) and panel: `npm test`. The messages in
// fixtures/ws_bench_spin.json were pushed by the real API during the spin plan on the
// MuJoCo bench with the centrifuge (scripts/record_dashboard_fixtures.py).
// Every number in them is a simulation number.

import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";

const d = await import("../.test-build/render.js");
const fixture = (name) => JSON.parse(readFileSync(new URL(`./fixtures/${name}`, import.meta.url), "utf8"));
const meta = fixture("scene_centrifuge_meta.json");
const spin = fixture("ws_bench_spin.json");
const plans = fixture("plans.json");
const menu = fixture("faults.json");
const close = (a, b, tol = 1e-9) => assert.ok(Math.abs(a - b) <= tol, `${a} != ${b}`);

test("a mesh's vertices and faces decode from base64", () => {
  const v = new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0]);
  const f = new Uint16Array([0, 1, 2]);
  const m = { name: "tri", n_vertices: 3, n_faces: 1, index_type: "uint16",
    vertices: Buffer.from(v.buffer).toString("base64"), faces: Buffer.from(f.buffer).toString("base64") };
  const out = d.meshArrays(m);
  assert.deepEqual([...out.vertices], [...v]);
  assert.ok(out.index instanceof Uint16Array);
  assert.deepEqual([...out.index], [0, 1, 2]);
});

test("turning about the vertical axis moves the position and the orientation", () => {
  const r = d.turnAboutZ([1, 0, 0.5], [1, 0, 0, 0], [0, 0], Math.PI / 2);
  close(r.pos[0], 0, 1e-12); close(r.pos[1], 1, 1e-12); close(r.pos[2], 0.5);
  close(r.quat[0], Math.cos(Math.PI / 4)); close(r.quat[3], Math.sin(Math.PI / 4));
});

test("the scene names the rotor, the plate and the bench setup", () => {
  assert.equal(meta.setup, "centrifuge");
  const names = meta.dynamic.map((b) => meta.bodies[b].name);
  assert.equal(names[meta.rotor.dynamic_index], "centrifuge_rotor");
  assert.ok(d.plateIndex(meta) >= 0);
});

test("the spin's frames carry the rotor's measured speed, up to the plan's 1000 rpm", () => {
  const frames = spin.filter((m) => m.type === "bench");
  assert.ok(frames.length > 20);
  assert.ok(frames.every((m) => m.setup === "centrifuge" && m.p.length === meta.dynamic.length * 7));
  const top = Math.max(...frames.map((m) => m.rpm));
  close(top, 1000, 5);
  assert.match(d.rpmCaption(top), /rotor 1000 rpm \(drawn slowed to 40 rpm/);
  assert.equal(d.rpmCaption(0), "rotor stopped");
  assert.equal(d.rpmCaption(undefined), "");
});

test("a fast rotor is drawn at 40 rpm, and lands where the physics has it once it slows", () => {
  const rotor = meta.rotor;
  const dt = 1 / 30;
  const w = (1000 * 2 * Math.PI) / 60;
  let offset = 0;
  let shown = 0;
  for (let i = 1; i <= 30; i++) { // one second of frames at 1000 rpm
    const truth = d.wrapAngle(w * dt * i);
    offset = d.stepRotorOffset(offset, shown, truth, 1000, dt);
    shown = truth + offset;
  }
  close(d.wrapAngle(shown), d.wrapAngle((40 * 2 * Math.PI) / 60), 1e-9); // 40 rpm for 1 s = 240 degrees
  for (let i = 0; i < 60; i++) offset = d.stepRotorOffset(offset, shown, 0, 0, dt); // stopped
  assert.ok(Math.abs(offset) < 0.01);
  // the rotor and a plate sitting in it turn together; a plate elsewhere stays put
  const frame = spin.filter((m) => m.type === "bench").find((m) => m.rpm > 900);
  const turned = d.withRotorOffset(frame.p, meta, 0.3);
  const k = rotor.dynamic_index * 7;
  close(d.wrapAngle(d.rotorAngle(turned, rotor) - d.rotorAngle(frame.p, rotor)), 0.3, 1e-9);
  const pk = d.plateIndex(meta) * 7;
  assert.notDeepEqual(turned.slice(pk, pk + 2), frame.p.slice(pk, pk + 2)); // the plate rides in the rotor
  const arm = 0;
  assert.deepEqual(turned.slice(arm, arm + 7), frame.p.slice(arm, arm + 7));
  assert.equal(turned.length, frame.p.length);
  assert.ok(k >= 0);
  const hotel = frame.p.slice();
  hotel.splice(pk, 3, 0.05, 0.22, 0.06); // the plate back in the hotel: not on the rotor
  assert.deepEqual(d.withRotorOffset(hotel, meta, 0.3).slice(pk, pk + 7), hotel.slice(pk, pk + 7));
});

test("replay finds the frame and the well colours at any time", () => {
  const rec = { run_id: "r", simulated: true, frame_dt: 1 / 30, setup: "centrifuge",
    frames: [[0, 1], [0.5, 2], [1.0, 3]], rpm: [0, 500, 1000],
    wells: [{ t: 0.4, rgb: [[1, 0, 0]] }, { t: 0.9, rgb: [[0, 0, 1]] }] };
  assert.equal(d.frameIndexAt(rec.frames, -1), 0);
  assert.equal(d.frameIndexAt(rec.frames, 0.7), 1);
  assert.equal(d.frameIndexAt(rec.frames, 5), 2);
  assert.deepEqual(d.recordingFrame(rec, 0.5), { t: 0.5, p: [2], rpm: 500 });
  assert.equal(d.wellsAt(rec, 0.1), null);
  assert.deepEqual(d.wellsAt(rec, 0.95), [[0, 0, 1]]);
  assert.deepEqual(d.recordingSpan(rec), [0, 1]);
  assert.equal(d.frameIndexAt([], 1), -1);
});

test("the live feed keeps the newest pose of the newest run and never goes back in time", () => {
  const feed = new d.BenchFeed();
  let calls = 0;
  const off = feed.subscribe(() => calls++);
  feed.hello({ run_id: "a", setup: "standard", frame: { t: 1, p: [0] }, wells: null });
  assert.equal(feed.now.runId, "a");
  feed.push({ type: "bench", run_id: "a", setup: "standard", t: 2, p: [1] });
  feed.push({ type: "bench", run_id: "a", setup: "standard", t: 1.5, p: [9] }); // late: ignored
  assert.deepEqual(feed.now.frame, { t: 2, p: [1] });
  feed.push({ type: "bench_wells", run_id: "a", rgb: [[1, 1, 1]] });
  assert.deepEqual(feed.now.wells, [[1, 1, 1]]);
  const frames = spin.filter((m) => m.type === "bench" || m.type === "bench_wells");
  for (const m of frames) feed.push(m);
  assert.equal(feed.now.setup, "centrifuge");
  assert.notEqual(feed.now.runId, "a");
  assert.ok(feed.now.wells && feed.now.wells.length === 96);
  assert.equal(calls, 3 + frames.length); // the late frame told no one
  off();
  feed.push({ type: "bench", run_id: "b", t: 0, p: [] });
  assert.equal(calls, 3 + frames.length);
});

test("bench messages don't touch the run view's state", () => {
  let s = d.initialLive;
  for (const m of spin) s = d.liveReducer(s, { type: "message", message: m });
  assert.equal(s.run.state, "DONE");
  assert.equal(s.run.options.setup, "centrifuge");
  const before = s;
  assert.equal(d.liveReducer(s, { type: "message", message: spin.find((m) => m.type === "bench") }), before);
});

test("the bench follows the plan, or the choice", () => {
  assert.equal(d.setupForPlan(["arm", "centrifuge"], "auto"), "centrifuge");
  assert.equal(d.setupForPlan(["arm", "ot2"], "auto"), "standard");
  assert.equal(d.setupForPlan(["arm", "centrifuge"], "standard"), "standard");
  assert.equal(d.setupForPlan(undefined, "auto"), "standard");
});

test("the launch panel offers the bench and the arm's pace", () => {
  const html = d.renderLaunch(plans, menu, false);
  assert.match(html, /data-testid="bench-setup"/);
  assert.match(html, /with the centrifuge in the physics/);
  assert.match(html, /data-testid="arm-pace"/);
  assert.match(html, /real time \(watch it in 3D\)/);
});

test("the 3D panel says it is a simulation", () => {
  const html = d.renderBench("centrifuge");
  assert.match(html, /SIMULATION · MuJoCo physics · bench with centrifuge · live/);
  assert.match(html, /The water in the wells is not simulated/);
  assert.match(d.renderBench("standard"), /standard bench/);
});
