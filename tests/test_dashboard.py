"""Milestone 9: the API serves the built dashboard, and the dashboard's test
fixtures still match what the API sends. (The dashboard's own tests run with
`npm test` in dashboard/; they replay these fixtures.)
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from benchpilot.api.app import create_app
from benchpilot.api.assistant_routes import make_assistant
from benchpilot.api.runner import PlainBackend, RunManager

ROOT = Path(__file__).resolve().parents[1]
DIST = ROOT / "dashboard" / "dist"
FIXTURES = ROOT / "dashboard" / "tests" / "fixtures"


def test_built_dashboard_is_served_at_root(tmp_path):
    if not (DIST / "index.html").is_file():
        pytest.skip("dashboard/dist is not built (cd dashboard && npm run build)")
    client = TestClient(create_app(RunManager(PlainBackend(), root=ROOT, runs_dir=tmp_path), dashboard_dir=DIST))
    page = client.get("/")
    assert page.status_code == 200 and "text/html" in page.headers["content-type"]
    assets = re.findall(r'(?:src|href)="(/assets/[^"]+)"', page.text)
    assert any(a.endswith(".js") for a in assets) and any(a.endswith(".css") for a in assets)
    for a in assets:
        r = client.get(a)
        assert r.status_code == 200 and len(r.content) > 100, a
    js = client.get(next(a for a in assets if a.endswith(".js"))).text
    assert "/api/ws" in js and "SIMULATION ONLY" in js
    assert client.get("/api/health").json()["mode"] == "plain"  # the API is not hidden by the page


def test_without_a_built_dashboard_root_says_so(tmp_path):
    client = TestClient(create_app(RunManager(PlainBackend(), root=ROOT, runs_dir=tmp_path),
                                   dashboard_dir=tmp_path / "nothing"))
    body = client.get("/").json()
    assert "not built" in body["message"] and body["simulated"] is True


def test_dashboard_fixtures_match_what_the_api_sends(tmp_path):
    """If the API's messages change, re-record: python scripts/record_dashboard_fixtures.py"""
    manager = RunManager(PlainBackend(), root=ROOT, runs_dir=tmp_path)
    client = TestClient(create_app(manager))
    r = client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": 50})
    assert r.status_code == 202
    assert manager.wait(30)
    fresh = client.get("/api/runs/current").json()
    recorded = json.loads((FIXTURES / "ws_done.json").read_text())
    last = recorded[-1]["run"]
    assert set(last) == set(fresh) - {"events"}
    assert set(last["steps"][0]) == set(fresh["steps"][0])
    assert set(last["machines"]["arm"]) == set(fresh["machines"]["arm"])
    assert json.loads((FIXTURES / "faults.json").read_text()) == client.get("/api/faults").json()
    assert {p["id"] for p in json.loads((FIXTURES / "plans.json").read_text())} <= {
        p["id"] for p in client.get("/api/plans").json()}


def test_assistant_fixtures_match_the_checker(tmp_path):
    """The dashboard's draft fixtures are what POST /api/assistant/check answers today."""
    manager = RunManager(PlainBackend(), root=ROOT, runs_dir=tmp_path)
    client = TestClient(create_app(manager, assistant=make_assistant(manager)))
    for name in ("draft_ok.json", "draft_too_much.json"):
        recorded = json.loads((FIXTURES / name).read_text())
        fresh = client.post("/api/assistant/check", json={"draft": recorded["draft"]}).json()
        assert set(fresh) == set(recorded), name
        assert fresh["ok"] == recorded["ok"] and fresh["issues"] == recorded["issues"], name
