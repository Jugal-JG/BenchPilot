"""Command line for the MuJoCo bench.  All numbers printed are SIMULATION numbers.

  python -m benchpilot.sim teach               solve the arm's poses -> sim/taught_poses.yaml
  python -m benchpilot.sim run --headless      run hotel -> OT-2 slot 1 -> reader -> hotel, no window
  python -m benchpilot.sim run --headless --snapshots runs/sim
                                               ...and save a picture at every stop
  python -m benchpilot.sim view                the same cycle in the MuJoCo viewer window
  python -m benchpilot.sim view --plate-friction 0.03
                                               a slippery plate: watch the grip check stop the arm
  python -m benchpilot.sim xml out.xml         save the assembled bench as one MJCF file

  Each command takes --setup standard (default: hotel, OT-2, reader) or --setup centrifuge
  (the same bench plus a centrifuge in the physics; the arm stands on a rail to reach it,
  and the cycle goes through the centrifuge and spins it).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

SIM_NOTE = "(simulation numbers: MuJoCo physics, not a real robot)"


def _print_report(rep) -> None:
    print(f"Cycle finished {SIM_NOTE}")
    for leg in rep.legs:
        print(f"  {leg['from']:>11} -> {leg['to']:<11}  plate now at: {leg['location_after']:<11}  "
              f"took {leg['sim_seconds']:.2f} s simulated")
    for p in rep.placements:
        frame = "Opentrons deck x/y" if p.nest == "ot2_slot_1" else "bench x/y"
        print(f"  placed at {p.nest:<11}: off by {p.dist_mm:.2f} mm ({frame}: {p.dx_mm:+.2f}, {p.dy_mm:+.2f} mm), "
              f"height {p.dz_mm:+.2f} mm, turned {p.yaw_deg:+.2f} deg")
    print(f"  arm touched the bench: {_hits(rep.arm_hits)}")
    grip = ", ".join(f"{k} {v:.2f} mm" for k, v in rep.grip_overlap_mm.items())
    print(f"  jaws pressed into the plate when gripping (at most 0.5 mm is fine): {grip}")
    slip = ", ".join(f"from {k} {v:.2f} mm" for k, v in rep.grip_slip_mm.items())
    print(f"  plate moved in the jaws while carried by friction (3 mm stops the arm): {slip}")
    if rep.clearance_checked:
        print(f"  deepest any arm part went into a bench part, drawn-only parts included: {_hits(rep.clearance_mm)}")
    for sp in rep.spins:
        print(f"  centrifuge: asked {sp['rpm_asked']:g} rpm, reached {sp['rpm_reached']:.1f} (lowest at speed "
              f"{sp['rpm_min_at_speed']:.1f}), {sp['seconds_at_speed']:g} s at speed, {sp['sim_seconds']:.1f} s simulated, "
              f"rotor indexed back to {sp['index_error_deg']:+.3f} deg (liquid not simulated)")
    print(f"  carried plate touched the bench: {_hits(rep.plate_hits)}")
    print(f"  plate pressed into a nest while being set down: {_hits(rep.landing_hits)}")
    print(f"  final plate location: {rep.final_location}")
    print(f"  {rep.sim_seconds:.1f} s simulated in {rep.wall_seconds:.1f} s of computer time")


def _hits(h: dict) -> str:
    return "no" if not h else ", ".join(f"{k} (overlap {v:.2f} mm)" for k, v in sorted(h.items()))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m benchpilot.sim", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("teach", help="solve and save the taught poses")
    r = sub.add_parser("run", help="run the plate cycle")
    r.add_argument("--headless", action="store_true", help="no window (the only mode for 'run')")
    r.add_argument("--snapshots", metavar="DIR", help="save a PNG at each stop into DIR")
    r.add_argument("--clearance", action="store_true",
                   help="every physics step, measure how deep any arm part goes into any bench part (~20 s)")
    v = sub.add_parser("view", help="run the plate cycle in the MuJoCo viewer")
    for p_ in (r, v):
        p_.add_argument("--plate-friction", type=float, metavar="MU",
                        help="the plate's friction (default 0.8); below about 0.06 the jaws can't hold it")
    r.add_argument("--spin-rpm", type=float, default=1000.0, help="centrifuge setup: rotor speed (default 1000)")
    r.add_argument("--spin-s", type=float, default=10.0, help="centrifuge setup: seconds at speed (default 10)")
    x = sub.add_parser("xml", help="write the assembled bench model to an MJCF file")
    x.add_argument("path")
    for p_ in (t, r, v, x):
        p_.add_argument("--setup", choices=["standard", "centrifuge"], default="standard",
                        help="standard = hotel, OT-2, reader (default); centrifuge = plus a centrifuge, arm on a rail")
    a = ap.parse_args(argv)

    if a.cmd == "teach":
        from .kinematics import poses_file, teach

        out = teach(setup=a.setup)
        print(f"Taught poses saved to {poses_file(a.setup)} {SIM_NOTE}")
        for loc, poses in out["locations"].items():
            for kind, p in poses.items():
                if not isinstance(p, dict) or "position_error_mm" not in p:
                    continue  # the tucked pose is a fixed arm shape, not solved for a target
                print(f"  {loc:<11} {kind:<8} position error {p['position_error_mm']:.3f} mm, "
                      f"tilt {p['tilt_deg']:.2f} deg, jaw angle error {p['jaw_yaw_error_deg']:+.2f} deg")
        for loc, poses in out["locations"].items():
            if "rail" in poses:
                print(f"  {loc:<11} the arm's carriage slides to {poses['rail']:+.3f} m on the rail")
        g = out["gripper"]
        print(f"  gripper: open {g['open_gap_mm']} mm between jaw tips")
        for loc, poses in out["locations"].items():
            gr = poses["grip"]
            print(f"  {loc:<11} grip: fixed jaw {gr['fixed_jaw_clearance_mm']:.2f} mm from the plate, moving jaw "
                  f"aimed {gr['moving_jaw_squeeze_mm']:.2f} mm past touching (its force limit stops it on the plate)")
        return 0

    if a.cmd == "xml":
        from .scene import write_xml

        write_xml(Path(a.path), a.setup)
        print(f"wrote {a.path}")
        return 0

    from .bench import Bench, BenchError

    if a.cmd == "run":
        on_stop = None
        if a.snapshots:
            import mujoco

            from .png import write_png

            out_dir = Path(a.snapshots)
            out_dir.mkdir(parents=True, exist_ok=True)
            bench = Bench(check_clearance=a.clearance, plate_friction=a.plate_friction, setup=a.setup)
            renderer = mujoco.Renderer(bench.m, 720, 960)
            count = [0]

            def on_stop(label: str) -> None:
                count[0] += 1
                for cam in ("overview", "front"):
                    renderer.update_scene(bench.d, camera=cam)
                    path = out_dir / f"{count[0]}_{label}_{cam}.png"
                    write_png(path, renderer.render())
                print(f"  snapshot: {out_dir / f'{count[0]}_{label}_*.png'}  (plate at {bench.plate_location()})")
        else:
            bench = Bench(check_clearance=a.clearance, plate_friction=a.plate_friction, setup=a.setup)
        try:
            rep = bench.run_cycle(on_stop, spin_rpm=a.spin_rpm, spin_s=a.spin_s)
        except BenchError as e:
            print(f"BENCH ERROR: {e}")
            return 1
        _print_report(rep)
        return 0 if rep.final_location == "hotel" else 1

    if a.cmd == "view":
        import mujoco.viewer

        bench = Bench(realtime=True, plate_friction=a.plate_friction, setup=a.setup)
        with mujoco.viewer.launch_passive(bench.m, bench.d) as viewer:
            bench.on_step = viewer.sync
            try:
                rep = bench.run_cycle()
                _print_report(rep)
            except BenchError as e:
                print(f"BENCH ERROR: {e}")
                print("Close the viewer window to exit.")
                while viewer.is_running():
                    bench.freeze()
                    bench._run(0.05)
                return 1
            print("Close the viewer window to exit.")
            while viewer.is_running():
                bench._run(0.05)
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
