// The MuJoCo bench in 3D, drawn in the browser with three.js from what the server sends
// (see src/bench3d.ts and benchpilot/sim/view3d.py). Live: the current run's frames as
// they arrive. Replay: a finished run's recording, with play, pause and a time slider.
// Every number shown is a simulation number.

import { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { ApiError, api } from "../api.ts";
import {
  BenchFeed, meshArrays, recordingFrame, recordingSpan, rotorAngle, rpmCaption, stepRotorOffset, wellsAt,
  withRotorOffset,
} from "../bench3d.ts";
import type { BenchFrame, Recording, SceneData, Setup } from "../bench3d.ts";
import { seconds } from "../logic.ts";

interface Props {
  feed: BenchFeed;
  /** Show this run's recording instead of the live feed (a run opened from the history). */
  replayRunId: string | null;
  /** The run on screen in the live view, and whether it has finished (then it can be replayed). */
  liveRunId: string | null;
  liveFinished: boolean;
  /** The bench to draw before any frame has arrived (from the plan picked to launch). */
  idleSetup: Setup;
}

const scenes = new Map<Setup, Promise<SceneData>>();
function loadScene(setup: Setup): Promise<SceneData> {
  let p = scenes.get(setup);
  if (!p) {
    p = api.scene(setup);
    p.catch(() => scenes.delete(setup)); // try again next time
    scenes.set(setup, p);
  }
  return p;
}

const SPEEDS = [1, 5, 20];

export function BenchView({ feed, replayRunId, liveRunId, liveFinished, idleSetup }: Props) {
  const host = useRef<HTMLDivElement>(null);
  const view = useRef<Viewer | null>(null);
  const [problem, setProblem] = useState<string | null>(null);
  const [setup, setSetup] = useState<Setup>(idleSetup);
  const [caption, setCaption] = useState("");
  // replay
  const [replayOf, setReplayOf] = useState<string | null>(null);
  const [rec, setRec] = useState<Recording | null>(null);
  const [recNote, setRecNote] = useState<string | null>(null);
  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState(5);
  const [playhead, setPlayhead] = useState(0);
  const play = useRef({ t: 0, playing: false, speed: 5 });

  const replaying = replayOf !== null;
  // which bench to draw: the replayed run's, else the live feed's, else the plan's
  const liveSetup = (): Setup => (feed.now.runId ? feed.now.setup : idleSetup);

  // A run opened from the history is replayed; going back to live stops the replay.
  useEffect(() => {
    setReplayOf(replayRunId);
  }, [replayRunId]);

  useEffect(() => {
    setRec(null);
    setRecNote(null);
    setPlaying(false);
    if (!replayOf) return;
    let gone = false;
    api.motion(replayOf).then((r) => {
      if (gone) return;
      setRec(r);
      const [t0] = recordingSpan(r);
      play.current.t = t0;
      setPlayhead(t0);
      if (r.setup) setSetup(r.setup);
    }).catch((e: unknown) => {
      if (!gone) setRecNote(e instanceof ApiError && e.status === 404
        ? "No 3D recording for this run (the stand-in arm, or a run from before the 3D view)."
        : `Can't load the recording: ${String(e)}`);
    });
    return () => { gone = true; };
  }, [replayOf]);

  // Follow the live feed's bench when not replaying.
  useEffect(() => {
    if (replaying) return;
    setSetup(liveSetup());
    return feed.subscribe(() => {
      const s = liveSetup();
      setSetup((old) => (old === s ? old : s));
    });
  }, [feed, replaying, idleSetup]);

  // Build the three.js view for this bench.
  useEffect(() => {
    const el = host.current;
    if (!el) return;
    let viewer: Viewer | null = null;
    let gone = false;
    loadScene(setup).then((scene) => {
      if (gone) return;
      try {
        viewer = new Viewer(el, scene);
      } catch (e) {
        setProblem(`This browser can't draw 3D (WebGL): ${String(e)}`);
        return;
      }
      setProblem(null);
      view.current = viewer;
    }).catch((e: unknown) => setProblem(`Can't load the 3D bench: ${e instanceof Error ? e.message : String(e)}`));
    return () => {
      gone = true;
      viewer?.dispose();
      if (view.current === viewer) view.current = null;
    };
  }, [setup]);

  // The drawing loop: the newest live frame, or the replay's frame at the playhead.
  useEffect(() => {
    let raf = 0;
    let last = performance.now();
    let shownCaption = "";
    let lastPlayheadPush = 0;
    const tick = (now: number) => {
      const dt = Math.min(0.1, (now - last) / 1000);
      last = now;
      const v = view.current;
      let frame: BenchFrame | null = null;
      let wells: number[][] | null = null;
      if (rec) {
        const st = play.current;
        const [t0, t1] = recordingSpan(rec);
        if (st.playing) {
          st.t = Math.min(t1, st.t + dt * st.speed);
          if (st.t >= t1) { st.playing = false; setPlaying(false); }
          if (now - lastPlayheadPush > 100) { lastPlayheadPush = now; setPlayhead(st.t); }
        }
        frame = recordingFrame(rec, Math.max(t0, st.t));
        wells = wellsAt(rec, st.t);
      } else if (!replaying && feed.now.setup === v?.setup) {
        frame = feed.now.frame;
        wells = feed.now.wells;
      }
      if (v) {
        v.show(frame, wells, dt);
        const text = frame
          ? `${seconds(frame.t)} simulated${frame.rpm !== undefined ? ` · ${rpmCaption(frame.rpm)}` : ""}`
          : "at rest: no frame from a run yet";
        if (text !== shownCaption) { shownCaption = text; setCaption(text); }
      }
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, [feed, rec, replaying]);

  const togglePlay = () => {
    if (!rec) return;
    const [t0, t1] = recordingSpan(rec);
    if (!playing && play.current.t >= t1) play.current.t = t0;
    play.current.playing = !playing;
    setPlaying(!playing);
  };
  const seek = (t: number) => {
    play.current.t = t;
    setPlayhead(t);
  };
  const changeSpeed = (s: number) => {
    play.current.speed = s;
    setSpeed(s);
  };
  const [t0, t1] = rec ? recordingSpan(rec) : [0, 0];

  return (
    <section className="panel bench3d" aria-label="3D bench">
      <div className="run-head">
        <h2>Bench in 3D</h2>
        <div className="run-actions">
          {!replayRunId && !replaying && liveFinished && liveRunId && (
            <button type="button" onClick={() => setReplayOf(liveRunId)}>Replay this run</button>
          )}
          {!replayRunId && replaying && <button type="button" onClick={() => setReplayOf(null)}>Back to live</button>}
        </div>
      </div>
      <div className="bench3d-stage">
        <div ref={host} className="bench3d-canvas" data-testid="bench3d-canvas" />
        <div className="bench3d-label" data-testid="sim-label">
          SIMULATION · MuJoCo physics · {setup === "centrifuge" ? "bench with centrifuge" : "standard bench"}
          {replaying ? " · replay" : " · live"}
        </div>
        {problem && <div className="bench3d-problem" role="alert">{problem}</div>}
      </div>
      <p className="small muted bench3d-caption" data-testid="bench3d-caption">{caption}</p>
      {replaying && (
        <div className="bench3d-replay">
          {recNote && <p className="small muted">{recNote}</p>}
          {rec && (
            <>
              <button type="button" onClick={togglePlay}>{playing ? "Pause" : "Play"}</button>
              <input type="range" aria-label="Replay time" min={t0} max={t1} step={0.01} value={playhead}
                     onChange={(e) => seek(Number(e.target.value))} />
              <select aria-label="Replay speed" value={speed} onChange={(e) => changeSpeed(Number(e.target.value))}>
                {SPEEDS.map((s) => <option key={s} value={s}>{s}× real time</option>)}
              </select>
              <span className="small muted">{seconds(playhead - t0)} of {seconds(t1 - t0)}{rec.partial ? " (still going)" : ""}</span>
            </>
          )}
        </div>
      )}
      <p className="small muted">
        Drawn from the physics: the arm, plate, reader tray{setup === "centrifuge" ? ", the arm's rail, the centrifuge rotor and lid" : ""} move;
        the OT-2's pipette doesn't. {setup === "centrifuge" ? "The water in the wells is not simulated. " : ""}Drag to turn, scroll to zoom.
      </p>
    </section>
  );
}

/** The three.js side: one Group per MuJoCo body, posed from each frame. */
class Viewer {
  readonly setup: Setup;
  private renderer: THREE.WebGLRenderer;
  private scene = new THREE.Scene();
  private camera: THREE.PerspectiveCamera;
  private controls: OrbitControls;
  private bodies: THREE.Group[] = [];
  private wells: THREE.MeshStandardMaterial[] = [];
  private resize: ResizeObserver;
  private rotorOffset = 0;
  private rotorShown: number | null = null;
  private lastFrame: BenchFrame | null = null;
  private lastWells: number[][] | null = null;
  private dirty = true;

  private el: HTMLElement;
  private data: SceneData;

  constructor(el: HTMLElement, data: SceneData) {
    this.el = el;
    this.data = data;
    this.setup = data.setup ?? "standard";
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    el.appendChild(this.renderer.domElement);
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
    this.camera.up.set(0, 0, 1); // MuJoCo: z up
    this.camera.position.set(...(data.camera.pos as [number, number, number]));
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(...(data.camera.target as [number, number, number]));
    this.controls.update();
    this.controls.addEventListener("change", () => { this.dirty = true; });
    this.scene.background = new THREE.Color(0xdfe4ea);
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f99, 2.2));
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(0.6, -0.8, 1.6);
    this.scene.add(sun);
    this.build();
    this.resize = new ResizeObserver(() => this.fit());
    this.resize.observe(el);
    this.fit();
  }

  private build(): void {
    const d = this.data;
    this.bodies = d.bodies.map((b) => {
      const g = new THREE.Group();
      g.position.set(b.pos[0], b.pos[1], b.pos[2]);
      g.quaternion.set(b.quat[1], b.quat[2], b.quat[3], b.quat[0]);
      this.scene.add(g);
      return g;
    });
    const meshGeoms = d.meshes.map((m) => {
      const { vertices, index } = meshArrays(m);
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(vertices, 3));
      geo.setIndex(new THREE.BufferAttribute(index, 1));
      geo.computeVertexNormals();
      return geo;
    });
    const wellIndex = new Map(d.wells.map((w, i) => [w, i]));
    this.wells = new Array(d.wells.length);
    for (const gm of d.geoms) {
      const geo = geometryFor(gm, meshGeoms);
      if (!geo) continue;
      const [r, g, b, a] = gm.rgba;
      const mat = new THREE.MeshStandardMaterial({
        color: new THREE.Color(r, g, b), transparent: a < 0.999, opacity: a, roughness: 0.75, metalness: 0.05,
        side: gm.type === "plane" ? THREE.DoubleSide : THREE.FrontSide,
      });
      if (gm.well !== undefined) {
        const k = wellIndex.get(gm.well);
        if (k !== undefined) this.wells[k] = mat;
      }
      const mesh = new THREE.Mesh(geo, mat);
      mesh.position.set(gm.pos[0], gm.pos[1], gm.pos[2]);
      mesh.quaternion.set(gm.quat[1], gm.quat[2], gm.quat[3], gm.quat[0]);
      this.bodies[gm.body]?.add(mesh);
    }
  }

  show(frame: BenchFrame | null, wells: number[][] | null, dt: number): void {
    const d = this.data;
    if (frame && frame.p.length === d.dynamic.length * 7) {
      let p = frame.p;
      if (d.rotor) {
        const truth = rotorAngle(p, d.rotor);
        this.rotorOffset = stepRotorOffset(this.rotorOffset, this.rotorShown, truth, frame.rpm ?? 0, dt);
        this.rotorShown = truth + this.rotorOffset;
        p = withRotorOffset(p, d, this.rotorOffset);
        if (this.rotorOffset !== 0) this.dirty = true;
      }
      if (frame !== this.lastFrame || d.rotor) {
        d.dynamic.forEach((b, i) => {
          const g = this.bodies[b];
          const k = i * 7;
          g.position.set(p[k], p[k + 1], p[k + 2]);
          g.quaternion.set(p[k + 4], p[k + 5], p[k + 6], p[k + 3]);
        });
        if (frame !== this.lastFrame) this.dirty = true;
        this.lastFrame = frame;
      }
    }
    if (wells && wells !== this.lastWells) {
      wells.forEach((c, i) => this.wells[i]?.color.setRGB(c[0], c[1], c[2]));
      this.lastWells = wells;
      this.dirty = true;
    }
    if (this.dirty) {
      this.renderer.render(this.scene, this.camera);
      this.dirty = false;
    }
  }

  private fit(): void {
    const w = Math.max(1, this.el.clientWidth);
    const h = Math.max(1, this.el.clientHeight);
    this.renderer.setSize(w, h, false);
    this.renderer.domElement.style.width = "100%";
    this.renderer.domElement.style.height = "100%";
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.dirty = true;
  }

  dispose(): void {
    this.resize.disconnect();
    this.controls.dispose();
    this.scene.traverse((o) => {
      if (o instanceof THREE.Mesh) {
        o.geometry.dispose();
        (o.material as THREE.Material).dispose();
      }
    });
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }
}

function geometryFor(g: { type: string; size: number[]; mesh?: number }, meshes: THREE.BufferGeometry[]): THREE.BufferGeometry | null {
  const [a, b, c] = g.size;
  switch (g.type) {
    case "box":
      return new THREE.BoxGeometry(2 * a, 2 * b, 2 * c);
    case "sphere":
      return new THREE.SphereGeometry(a, 20, 14);
    case "ellipsoid":
      return new THREE.SphereGeometry(1, 20, 14).scale(a, b, c);
    case "cylinder": // MuJoCo: radius, half length along z; three.js: along y
      return new THREE.CylinderGeometry(a, a, 2 * b, 32).rotateX(Math.PI / 2);
    case "capsule":
      return new THREE.CapsuleGeometry(a, 2 * b, 6, 16).rotateX(Math.PI / 2);
    case "plane":
      return new THREE.PlaneGeometry(a > 0 ? 2 * a : 4, b > 0 ? 2 * b : 4);
    case "mesh":
      return g.mesh !== undefined ? meshes[g.mesh] ?? null : null;
    default:
      return null;
  }
}
