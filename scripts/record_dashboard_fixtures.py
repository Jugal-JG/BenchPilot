"""Record what the API really sends, for the dashboard's tests (dashboard/tests/fixtures/).

    python scripts/record_dashboard_fixtures.py

Runs the water run twice with the stand-in machines through the real API and
WebSocket (one run DONE, one with an injected drop_plate fault) and saves every
pushed message, plus /api/plans and /api/faults. The dashboard's tests replay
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
from benchpilot.api.runner import PlainBackend, RunManager  # noqa: E402

OUT = ROOT / "dashboard" / "tests" / "fixtures"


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
        client = TestClient(create_app(manager))
        fast = {"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": 50}
        runs = {
            "ws_done.json": record(client, fast),
            "ws_plate_dropped.json": record(client, {**fast, "faults": ["arm_ot2_to_reader:drop_plate"]}),
        }
        for name, messages in runs.items():
            (OUT / name).write_text(json.dumps(messages, indent=1) + "\n", encoding="utf-8")
        (OUT / "plans.json").write_text(json.dumps(client.get("/api/plans").json(), indent=1) + "\n")
        (OUT / "faults.json").write_text(json.dumps(client.get("/api/faults").json(), indent=1) + "\n")
    print(f"wrote {len(list(OUT.glob('*.json')))} files to {OUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
