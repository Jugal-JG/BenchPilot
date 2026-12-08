// Pure logic for the 3D bench view (no three.js, no React), tested with `npm test`.
//
// The server describes the MuJoCo bench once (GET /api/sim/scene) and then sends where
// each moving body is, ~30 times per simulated second ("bench" messages, and a run's
// recording at GET /api/runs/{id}/motion). See benchpilot/sim/view3d.py.
// Every number here is a simulation number: metres, MuJoCo's world frame, z up,
// quaternions as w x y z.

export type Setup = "standard" | "centrifuge";

export interface SceneBody {
  name: string;
  dynamic: boolean;
  pos: number[];
  quat: number[];
}

export interface SceneGeom {
  name: string;
  body: number;
  type: "plane" | "sphere" | "capsule" | "ellipsoid" | "cylinder" | "box" | "mesh";
  size: number[];
  pos: number[];
  quat: number[];
  rgba: number[];
  mesh?: number;
  well?: string;
}

export interface SceneMesh {
  name: string;
  n_vertices: number;
  n_faces: number;
  vertices: string; // base64, little-endian float32 x y z
  index_type: "uint16" | "uint32";
  faces: string; // base64, little-endian
}

export interface RotorInfo {
  dynamic_index: number; // which entry of `dynamic` is the rotor
  carried: number[]; // dynamic entries fixed to the rotor (the rotor itself included)
  center: number[]; // x, y of its axis
  axis: number[];
  radius: number;
  plate_reach: number; // a plate closer than this to the axis rides on the rotor
}

export interface SceneData {
  simulated: true;
  setup?: Setup;
  bodies: SceneBody[];
  dynamic: number[];
  geoms: SceneGeom[];
  meshes: SceneMesh[];
  wells: string[];
  frame_dt: number;
  camera: { pos: number[]; target: number[] };
  rotor?: RotorInfo | null;
}

export interface BenchFrame {
  t: number;
  p: number[]; // x y z qw qx qy qz for each dynamic body
  rpm?: number;
}

export interface Recording {
  run_id: string;
  setup?: Setup;
  simulated: true;
  frame_dt: number;
  frames: number[][]; // [t, ...p]
  wells: { t: number; rgb: number[][] }[];
  rpm?: number[];
  partial?: boolean;
}

// ---- decoding ---------------------------------------------------------------------------

export function base64Bytes(b64: string): Uint8Array {
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}

/** A mesh's vertices and triangle indices as typed arrays (copied, so they are aligned). */
export function meshArrays(m: SceneMesh): { vertices: Float32Array; index: Uint16Array | Uint32Array } {
  const v = base64Bytes(m.vertices);
  const f = base64Bytes(m.faces);
  const vertices = new Float32Array(v.buffer.slice(v.byteOffset, v.byteOffset + v.byteLength));
  const fb = f.buffer.slice(f.byteOffset, f.byteOffset + f.byteLength);
  const index = m.index_type === "uint16" ? new Uint16Array(fb) : new Uint32Array(fb);
  return { vertices, index };
}

export function plateIndex(scene: SceneData): number {
  return scene.dynamic.findIndex((b) => scene.bodies[b]?.name === "plate");
}

// ---- quaternions (w x y z) ----------------------------------------------------------------

export function quatMul(a: number[], b: number[]): number[] {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}

/** Turn about the vertical axis through `center` (x, y) by `angle` radians. */
export function turnAboutZ(pos: number[], quat: number[], center: number[], angle: number): { pos: number[]; quat: number[] } {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const dx = pos[0] - center[0];
  const dy = pos[1] - center[1];
  return {
    pos: [center[0] + c * dx - s * dy, center[1] + s * dx + c * dy, pos[2]],
    quat: quatMul([Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)], quat),
  };
}

/** The rotor's angle about its (vertical) axis, from its quaternion in a frame. */
export function rotorAngle(p: number[], rotor: RotorInfo): number {
  const k = rotor.dynamic_index * 7;
  return 2 * Math.atan2(p[k + 6], p[k + 3]);
}

export function wrapAngle(a: number): number {
  return a - 2 * Math.PI * Math.round(a / (2 * Math.PI));
}

// ---- drawing a fast rotor ---------------------------------------------------------------------

/** rpm: above this the rotor is drawn turning at this speed instead. 1000 rpm turns 200
 *  degrees between two frames, which on screen looks like a slow or backwards wobble. */
export const DISPLAY_RPM_MAX = 40;

/** How far to turn the rotor (and a plate riding on it) from where the physics has it, so
 *  that it turns on screen at no more than DISPLAY_RPM_MAX. `offset` is the last value this
 *  returned, `trueAngle` the rotor's angle in the newest frame, dt seconds of screen time.
 *  Slow again: the offset fades out, so the rotor lands where the physics has it. */
export function stepRotorOffset(offset: number, prevShown: number | null, trueAngle: number, rpm: number, dt: number): number {
  if (Math.abs(rpm) > DISPLAY_RPM_MAX && prevShown !== null) {
    const shown = prevShown + Math.sign(rpm) * (DISPLAY_RPM_MAX * 2 * Math.PI / 60) * dt;
    return wrapAngle(shown - trueAngle);
  }
  return Math.abs(offset) < 1e-4 ? 0 : wrapAngle(offset) * Math.exp(-dt / 0.4);
}

/** The frame's poses with the rotor, what is fixed to it and a plate in it turned by `offset`. */
export function withRotorOffset(p: number[], scene: SceneData, offset: number): number[] {
  const rotor = scene.rotor;
  if (!rotor || offset === 0) return p;
  const out = p.slice();
  const moved = new Set(rotor.carried);
  const plate = plateIndex(scene);
  if (plate >= 0) {
    const k = plate * 7;
    if (Math.hypot(p[k] - rotor.center[0], p[k + 1] - rotor.center[1]) < rotor.plate_reach) moved.add(plate);
  }
  for (const i of moved) {
    const k = i * 7;
    const r = turnAboutZ(p.slice(k, k + 3), p.slice(k + 3, k + 7), rotor.center, offset);
    out.splice(k, 7, ...r.pos, ...r.quat);
  }
  return out;
}

export function rpmCaption(rpm: number | undefined): string {
  if (rpm === undefined) return "";
  const r = Math.abs(rpm);
  if (r < 0.5) return "rotor stopped";
  const text = `rotor ${Math.round(r)} rpm`;
  return r > DISPLAY_RPM_MAX ? `${text} (drawn slowed to ${DISPLAY_RPM_MAX} rpm so you can follow it)` : text;
}

// ---- replay -------------------------------------------------------------------------------------

/** The last frame at or before simulated time t (the first one before the start). */
export function frameIndexAt(frames: number[][], t: number): number {
  let lo = 0;
  let hi = frames.length - 1;
  if (hi < 0) return -1;
  if (t <= frames[0][0]) return 0;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (frames[mid][0] <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

export function recordingFrame(rec: Recording, t: number): BenchFrame | null {
  const i = frameIndexAt(rec.frames, t);
  if (i < 0) return null;
  const row = rec.frames[i];
  const f: BenchFrame = { t: row[0], p: row.slice(1) };
  if (rec.rpm && rec.rpm.length === rec.frames.length) f.rpm = rec.rpm[i];
  return f;
}

export function wellsAt(rec: Recording, t: number): number[][] | null {
  let out: number[][] | null = null;
  for (const w of rec.wells) {
    if (w.t <= t + 1e-9) out = w.rgb;
    else break;
  }
  return out;
}

export function recordingSpan(rec: Recording): [number, number] {
  if (!rec.frames.length) return [0, 0];
  return [rec.frames[0][0], rec.frames[rec.frames.length - 1][0]];
}

// ---- the live feed --------------------------------------------------------------------------------

export interface BenchNow {
  runId: string | null;
  setup: Setup;
  frame: BenchFrame | null;
  wells: number[][] | null;
}

export type BenchMessage =
  | { type: "bench"; run_id: string; setup?: Setup; t: number; p: number[]; rpm?: number }
  | { type: "bench_wells"; run_id: string; setup?: Setup; rgb: number[][] };

export interface BenchHello {
  run_id: string;
  setup?: Setup;
  frame: BenchFrame | null;
  wells: number[][] | null;
}

/** The newest pose and well colours from the WebSocket. Kept outside React state: frames
 *  come ~30 times a second, and only the 3D view needs them (it reads `now` each frame). */
export class BenchFeed {
  now: BenchNow = { runId: null, setup: "standard", frame: null, wells: null };
  private listeners = new Set<() => void>();

  hello(b: BenchHello | null | undefined): void {
    if (!b) return;
    this.now = { runId: b.run_id, setup: b.setup ?? "standard", frame: b.frame, wells: b.wells };
    this.notify();
  }

  push(m: BenchMessage): void {
    const fresh = m.run_id !== this.now.runId;
    const base: BenchNow = fresh
      ? { runId: m.run_id, setup: m.setup ?? "standard", frame: null, wells: null }
      : { ...this.now, setup: m.setup ?? this.now.setup };
    if (m.type === "bench") {
      // frames can cross on the wire: never go back in simulated time within a run
      if (!fresh && base.frame && m.t < base.frame.t) return;
      base.frame = { t: m.t, p: m.p, ...(m.rpm !== undefined ? { rpm: m.rpm } : {}) };
    } else {
      base.wells = m.rgb;
    }
    this.now = base;
    this.notify();
  }

  subscribe(fn: () => void): () => void {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  }

  private notify(): void {
    for (const fn of this.listeners) fn();
  }
}

/** Which bench a plan runs on with the MuJoCo arm (the server's setup "auto"). */
export function setupForPlan(machines: string[] | undefined, choice: "auto" | Setup): Setup {
  if (choice !== "auto") return choice;
  return (machines ?? []).includes("centrifuge") ? "centrifuge" : "standard";
}
