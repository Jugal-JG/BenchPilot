"""Record what the API really sends, for the dashboard's tests (dashboard/tests/fixtures/).

    python scripts/record_dashboard_fixtures.py

Runs the water run twice with the stand-in machines through the real API and
WebSocket (one run DONE, one with an injected drop_plate fault) and saves every
pushed message, plus /api/plans and /api/faults and two answers of the plan
assistant's checker (a good draft, and one with an impossible volume). It also runs the spin
plan on the MuJoCo bench with the centrifuge and keeps a sample of the 3D view's messages
(ws_bench_spin.json) and the parts of that bench's scene the 3D logic needs
(scene_centrifuge_meta.json; the meshes are left out). The dashboard's tests replay
these messages, so they test against the API's real format. Re-run this after
changing the API's messages. Every number in them is a simulation number.
"""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from fastapi.testclient import TestClient  # noqa: E402

from benchpilot.api.app import create_app  # noqa: E402
from benchpilot.api.assistant_routes import make_assistant  # noqa: E402
from benchpilot.api.runner import PlainBackend, RunManager  # noqa: E402

OUT = ROOT / "dashboard" / "tests" / "fixtures"

EXAMPLE_DRAFT = {
    "name": "dye_fill",
    "description": "Dyed water into every well, then a volume check.",
    "labware": [
        {"slot": 1, "load_name": "corning_96_wellplate_360ul_flat", "label": "assay plate"},
        {"slot": 2, "load_name": "opentrons_96_tiprack_300ul", "label": ""},
        {"slot": 3, "load_name": "nest_12_reservoir_15ml", "label": "water + dye"},
    ],
    "pipette": "p300_single_gen2",
    "mount": "left",
    "transfers": [{"source_slot": 3, "source_well": "A1", "dest_wells": ["all"], "volume_ul": 100, "new_tip": "once"}],
    "read": {"wavelength_nm": 600, "tolerance_pct": 5},
    "assumptions": [],
}


def record(client: TestClient, body: dict) -> list[dict]:
    messages = []
    with client.websocket_connect("/api/ws") as ws:
        messages.append(ws.receive_json())  # hello
        r = client.post("/api/runs", json=body)
        assert r.status_code == 202, r.text
        while True:
            m = ws.receive_json()
            messages.append(m)
            if m["type"] == "run_finished":
                break
    return messages


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        manager = RunManager(PlainBackend(), root=ROOT, runs_dir=Path(tmp) / "runs")
        client = TestClient(create_app(manager, assistant=make_assistant(manager)))
        fast = {"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": 50}
        runs = {
            "ws_done.json": record(client, fast),
            "ws_plate_dropped.json": record(client, {**fast, "faults": ["arm_ot2_to_reader:drop_plate"]}),
        }
        spin = record(client, {"plan": "water_spin_run", "arm": "mujoco", "ot2": "fake"})
        bench = [m for m in spin if m["type"] == "bench"]
        spun = [m for m in bench if m.get("rpm", 0) > 900]
        keep = {id(m) for m in bench[:: max(1, len(bench) // 50)]} | {id(m) for m in spun[:: max(1, len(spun) // 10)]}
        runs["ws_bench_spin.json"] = [m for m in spin if m["type"] != "bench" or id(m) in keep]
        from benchpilot.sim.view3d import scene_for_browser

        scene = scene_for_browser(setup="centrifuge")
        meta = {k: scene[k] for k in ("simulated", "setup", "bodies", "dynamic", "wells", "frame_dt", "camera", "rotor")}
        (OUT / "scene_centrifuge_meta.json").write_text(json.dumps(meta, indent=1) + "\n", encoding="utf-8")
        for name, messages in runs.items():
            (OUT / name).write_text(json.dumps(messages, indent=1) + "\n", encoding="utf-8")
        (OUT / "plans.json").write_text(json.dumps(client.get("/api/plans").json(), indent=1) + "\n")
        (OUT / "faults.json").write_text(json.dumps(client.get("/api/faults").json(), indent=1) + "\n")
        # the plan assistant's checker, on a good draft and on one with an impossible volume
        for name, volume in (("draft_ok.json", 100), ("draft_too_much.json", 500)):
            draft = {**EXAMPLE_DRAFT, "transfers": [{**EXAMPLE_DRAFT["transfers"][0], "volume_ul": volume}]}
            r = client.post("/api/assistant/check", json={"draft": draft})
            assert r.status_code == 200, r.text
            (OUT / name).write_text(json.dumps(r.json(), indent=1) + "\n", encoding="utf-8")
    print(f"wrote {len(list(OUT.glob('*.json')))} files to {OUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
