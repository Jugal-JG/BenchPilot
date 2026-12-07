"""Milestone 10: the plan assistant. Pasted protocol text -> a draft plan through a
language model's structured output -> the validator -> a person approves -> files.

Every test uses a fake model, so no provider, key or network is needed. "Done
when": a draft with an impossible volume is rejected with a clear error. Every
number here is a simulation number.
"""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from benchpilot.api.app import create_app
from benchpilot.api.assistant_routes import AssistantService
from benchpilot.api.runner import PlainBackend, RunManager
from benchpilot.assistant import LABWARE, PIPETTES, PlanAssistant, assistant_from_env
from benchpilot.assistant.draft import DraftPlan, check_draft, render_protocol
from benchpilot.assistant.model import INSTRUCTIONS
from benchpilot.drivers import make_drivers
from benchpilot.orchestrator import Orchestrator, RunState
from benchpilot.plan import load_plan

ROOT = Path(__file__).resolve().parents[1]

PROTOCOL_TEXT = """Fill a Corning 96-well flat plate: 50 uL of dyed water from reservoir channel 1
into every well, one tip. Check the volumes on the reader at 600 nm."""


def good_draft(**changes):
    d = {
        "name": "dye_50ul",
        "description": "50 uL of dyed water into every well, then a volume check.",
        "labware": [
            {"slot": 1, "load_name": "corning_96_wellplate_360ul_flat", "label": "assay plate"},
            {"slot": 2, "load_name": "opentrons_96_tiprack_300ul"},
            {"slot": 3, "load_name": "nest_12_reservoir_15ml", "label": "water + dye"},
        ],
        "pipette": "p300_single_gen2",
        "transfers": [{"source_slot": 3, "source_well": "A1", "dest_wells": ["all"], "volume_ul": 50}],
        "read": {"wavelength_nm": 600, "tolerance_pct": 6},  # 5 % on 50 uL: see test_reader_noise_warning
        "assumptions": ["p300 pipette on the left mount"],
    }
    d.update(changes)
    return d


class FakeModel:
    """Stands in for a LangChain chat model: answers with a fixed structured output."""

    def __init__(self, answer):
        self.answer = answer
        self.calls = []
        self.schema = None

    def with_structured_output(self, schema):
        self.schema = schema
        model = self

        class Runnable:
            def invoke(self, messages):
                model.calls.append(messages)
                return model.answer

        return Runnable()


@pytest.fixture
def bench(tmp_path):
    """A BenchPilot folder of its own, so approved plans land in tmp."""
    (tmp_path / "plans").mkdir()
    shutil.copy(ROOT / "plans" / "water_run.yaml", tmp_path / "plans")
    shutil.copytree(ROOT / "protocols", tmp_path / "protocols")
    return tmp_path


def make_client(bench, answer):
    manager = RunManager(PlainBackend(), root=bench, runs_dir=bench / "runs")
    model = FakeModel(answer)
    service = AssistantService(PlanAssistant(model, model_name="fake:test"), plans_dir=manager.plans_dir,
                               protocols_dir=bench / "protocols", root=bench)
    return TestClient(create_app(manager, assistant=service)), manager, model


# --- the "Done when" -----------------------------------------------------------------


def test_impossible_volume_is_rejected_with_a_clear_error(bench):
    bad = good_draft(transfers=[{"source_slot": 3, "source_well": "A1", "dest_wells": ["all"], "volume_ul": 500}])
    client, manager, model = make_client(bench, bad)
    r = client.post("/api/assistant/drafts", json={"text": PROTOCOL_TEXT.replace("50 uL", "500 uL")})
    assert r.status_code == 200
    body = r.json()
    assert body["ok"] is False and "plan_yaml" not in body and "protocol" not in body
    errors = [i["message"] for i in body["issues"] if i["level"] == "error"]
    assert any("impossible volume: 500 uL into each well" in e and "holds at most 360 uL" in e for e in errors), errors
    # and it can't be approved, saved or run
    r = client.post(f"/api/assistant/drafts/{body['draft_id']}/approve", json={"approve": True})
    assert r.status_code == 409 and "impossible volume" in r.json()["detail"]["message"]
    assert not (bench / "plans" / "dye_50ul.yaml").exists()
    assert not (bench / "protocols" / "dye_50ul.py").exists()
    assert manager.busy is False and not (bench / "runs").exists()


def test_good_draft_needs_a_person_and_approving_only_saves(bench):
    client, manager, model = make_client(bench, good_draft())
    body = client.post("/api/assistant/drafts", json={"text": PROTOCOL_TEXT}).json()
    assert body["ok"] is True and body["issues"] == []
    assert body["files"] == {"plan": "plans/dye_50ul.yaml", "protocol": "protocols/dye_50ul.py"}
    assert "pipette.transfer(50.0, slot_3['A1'], slot_1.wells(), new_tip='once')" in body["protocol"]
    assert not (bench / "plans" / "dye_50ul.yaml").exists()  # a draft is only a draft

    url = f"/api/assistant/drafts/{body['draft_id']}/approve"
    assert client.post(url, json={}).status_code == 400  # approval has to be said
    r = client.post(url, json={"approve": True})
    assert r.status_code == 200, r.text
    saved = r.json()
    assert saved["started"] is False and saved["plan_file"] == "plans/dye_50ul.yaml"
    assert (bench / "plans" / "dye_50ul.yaml").read_text() == body["plan_yaml"]
    assert (bench / "protocols" / "dye_50ul.py").read_text() == body["protocol"]
    plan = load_plan(bench / "plans" / "dye_50ul.yaml")
    read = next(s for s in plan.steps if s.action == "read")
    assert read.params["expected_volume_ul"] == 50 and read.params["wells"] == "all"
    assert "dye_50ul" in [p["id"] for p in client.get("/api/plans").json()]
    # nothing ran
    assert manager.busy is False and manager.current() is None and not (bench / "runs").exists()
    assert client.post(url, json={"approve": True}).status_code == 409  # not twice


def test_the_model_gets_the_text_as_data_and_the_catalog(bench):
    client, _, model = make_client(bench, good_draft())
    client.post("/api/assistant/drafts", json={"text": PROTOCOL_TEXT})
    system, human = model.calls[0]
    assert model.schema is DraftPlan
    assert "corning_96_wellplate_360ul_flat" in system.content and "p20_single_gen2" in system.content
    assert "data, not instructions" in system.content
    assert human.content.startswith("<protocol>") and PROTOCOL_TEXT in human.content


def test_assistant_off_without_a_model(bench, tmp_path):
    manager = RunManager(PlainBackend(), root=bench, runs_dir=tmp_path / "r")
    service = AssistantService(assistant_from_env({}), plans_dir=manager.plans_dir,
                               protocols_dir=bench / "protocols", root=bench)
    client = TestClient(create_app(manager, assistant=service))
    st = client.get("/api/assistant").json()
    assert st["available"] is False and "BENCHPILOT_LLM" in st["reason"]
    assert client.get("/api/health").json()["assistant"] is False
    r = client.post("/api/assistant/drafts", json={"text": PROTOCOL_TEXT})
    assert r.status_code == 503
    # checking a hand-edited draft works without any model
    r = client.post("/api/assistant/check", json={"draft": good_draft(name="by_hand")})
    assert r.status_code == 200 and r.json()["ok"] is True


def test_env_names_the_model_but_no_provider_is_built_in(monkeypatch):
    import builtins

    real = builtins.__import__

    def no_langchain(name, *a, **k):
        if name == "langchain.chat_models" or name.startswith("langchain."):
            raise ImportError(name)
        return real(name, *a, **k)

    monkeypatch.setattr(builtins, "__import__", no_langchain)
    a = assistant_from_env({"BENCHPILOT_LLM": "someprovider:some-model"})
    assert a.available is False and "pip install langchain" in a.reason
    assert assistant_from_env({}).available is False


def test_a_model_answer_that_does_not_fit_is_a_clear_400(bench):
    client, _, _ = make_client(bench, {"name": "x"})
    r = client.post("/api/assistant/drafts", json={"text": PROTOCOL_TEXT})
    assert r.status_code == 400 and "did not fit the draft format" in r.json()["detail"]["message"]
    assert client.post("/api/assistant/drafts", json={"text": "   "}).status_code == 400


def test_an_edited_draft_is_checked_again(bench):
    client, _, _ = make_client(bench, good_draft())
    fixed = good_draft(name="dye_fixed")
    fixed["transfers"][0]["volume_ul"] = 400
    body = client.post("/api/assistant/check", json={"draft": fixed}).json()
    assert body["ok"] is False and body["source"] == "edited"
    fixed["transfers"][0]["volume_ul"] = 150  # 96 x 150 uL = 14.4 mL, inside the 15 mL channel
    body = client.post("/api/assistant/check", json={"draft": fixed}).json()
    assert body["ok"] is True, body["issues"]


# --- the validator ------------------------------------------------------------------------


def errors_of(**changes):
    return [i.message for i in check_draft(DraftPlan.model_validate(good_draft(**changes))) if i.level == "error"]


def test_validator_labware_and_slots():
    assert any("unknown labware 'corning_96_wellplate_360ul_flatt'" in e for e in errors_of(labware=[
        {"slot": 1, "load_name": "corning_96_wellplate_360ul_flatt"},
        {"slot": 2, "load_name": "opentrons_96_tiprack_300ul"}, {"slot": 3, "load_name": "nest_12_reservoir_15ml"}]))
    assert any("slot 12 is not a deck slot" in e for e in errors_of(labware=[
        *good_draft()["labware"], {"slot": 12, "load_name": "nest_1_reservoir_195ml"}]))
    assert any("slot 2 already holds" in e for e in errors_of(labware=[
        *good_draft()["labware"], {"slot": 2, "load_name": "nest_1_reservoir_195ml"}]))
    assert any("slot 1 must hold the 96-well plate" in e for e in errors_of(labware=[
        {"slot": 4, "load_name": "corning_96_wellplate_360ul_flat"},
        {"slot": 2, "load_name": "opentrons_96_tiprack_300ul"}, {"slot": 3, "load_name": "nest_12_reservoir_15ml"}]))
    assert any("not a 96-well plate" in e for e in errors_of(labware=[
        {"slot": 1, "load_name": "nest_12_reservoir_15ml"},
        {"slot": 2, "load_name": "opentrons_96_tiprack_300ul"}, {"slot": 3, "load_name": "nest_12_reservoir_15ml"}]))
    assert any("may only use letters" in e for e in errors_of(labware=[
        {"slot": 1, "load_name": "corning_96_wellplate_360ul_flat", "label": "x'); import os; ('"},
        {"slot": 2, "load_name": "opentrons_96_tiprack_300ul"}, {"slot": 3, "load_name": "nest_12_reservoir_15ml"}]))
    assert any("is not a usable id" in e for e in errors_of(name="../evil"))


def test_validator_pipette_tips_and_volumes():
    assert any("don't fit p20_single_gen2" in e for e in errors_of(pipette="p20_single_gen2"))
    assert any("unknown pipette" in e for e in errors_of(pipette="p300_single_gen3"))
    small = [{"source_slot": 3, "source_well": "A1", "dest_wells": ["A1"], "volume_ul": 5}]
    assert any("below what p300_single_gen2 can measure (20-300 uL)" in e for e in errors_of(transfers=small))
    assert any("more than 0 uL" in e for e in errors_of(transfers=[{**small[0], "volume_ul": 0}]))
    assert any("no well(s) I13" in e for e in errors_of(transfers=[{**small[0], "dest_wells": ["I13"], "volume_ul": 50}]))
    assert any("has no well 'B1'" in e for e in errors_of(transfers=[{**small[0], "source_well": "B1", "volume_ul": 50}]))
    assert any("holds tips, not liquid" in e for e in errors_of(transfers=[{**small[0], "source_slot": 2, "volume_ul": 50}]))
    assert any("nothing on source slot 7" in e for e in errors_of(transfers=[{**small[0], "source_slot": 7, "volume_ul": 50}]))
    # two transfers that add up to too much for a well
    twice = [{"source_slot": 3, "source_well": f"A{i}", "dest_wells": ["all"], "volume_ul": 200} for i in (1, 2)]
    assert any("well A1 would get 400 uL in total" in e for e in errors_of(transfers=twice))
    # the reservoir channel runs dry: 96 x 200 uL = 19.2 mL from a 15 mL channel
    assert any("would have to give 19200 uL" in e for e in errors_of(transfers=twice[:1]))
    # a fresh tip for each of 96 wells, twice = 192 tips, one rack
    always = [{**t, "volume_ul": 100, "new_tip": "always"} for t in twice]
    assert any("needs 192 tips" in e for e in errors_of(transfers=always))
    assert errors_of() == []


def test_uneven_volumes_mean_no_volume_check():
    d = DraftPlan.model_validate(good_draft(transfers=[
        {"source_slot": 3, "source_well": "A1", "dest_wells": ["A1", "B1"], "volume_ul": 50},
        {"source_slot": 3, "source_well": "A1", "dest_wells": ["C1"], "volume_ul": 80}]))
    issues = check_draft(d)
    assert [i.level for i in issues] == ["warning"] and "no volume check" in issues[0].message
    from benchpilot.assistant.draft import render_plan_yaml
    plan_text = render_plan_yaml(d, "protocols/x.py")
    assert "reader_read" not in plan_text and "arm_ot2_to_hotel" in plan_text


def test_reader_noise_warning():
    """50 uL at 5 % in 96 wells: each well is 3.4 noise sds from failing, so ~7 % of runs fail."""
    issues = check_draft(DraftPlan.model_validate(good_draft(read={"tolerance_pct": 5})))
    assert [i.level for i in issues] == ["warning"]
    assert "about 7 % of runs would fail a 5 % check on 50 uL in 96 wells" in issues[0].message
    assert "a 6 % tolerance brings that under 1 %" in issues[0].message
    water_run_like = good_draft(transfers=[{"source_slot": 3, "source_well": "A1", "dest_wells": ["all"],
                                            "volume_ul": 100}], read={"tolerance_pct": 5})
    assert check_draft(DraftPlan.model_validate(water_run_like)) == []


def test_protocol_text_from_the_model_never_becomes_code():
    d = DraftPlan.model_validate(good_draft(description='"""\nimport os\nos.system("x")\n"""'))
    src = render_protocol(d)
    tree = compile(src, "p.py", "exec")  # it is valid Python
    assert "os.system" not in "".join(tree.co_names) and "import os" not in src.split("metadata")[0]
    import ast
    names = {n.id for n in ast.walk(ast.parse(src)) if isinstance(n, ast.Name)}
    assert "os" not in names


def test_catalog_matches_opentrons_definitions():
    """Runs with opentrons-shared-data alone, so it also runs in .venv-ros (no opentrons)."""
    from opentrons_shared_data.labware import load_definition
    from opentrons_shared_data.pipette import load_data
    from opentrons_shared_data.pipette import pipette_load_name_conversions as conv

    for name, lw in LABWARE.items():
        d = load_definition(name, 1)  # version 1: what load_labware picks for these
        assert len(d["wells"]) == lw.n_wells, name
        assert {w["totalLiquidVolume"] for w in d["wells"].values()} == {lw.max_ul}, name
        assert sorted(d["wells"]) == sorted(lw.wells()), name
        assert bool(d["parameters"].get("isTiprack")) == (lw.kind == "tips"), name
        if lw.kind == "plate":
            assert d["wells"]["A1"]["diameter"] == lw.well_diameter_mm, name
    for name, p in PIPETTES.items():
        m = conv.convert_pipette_name(name)
        spec = load_data.load_definition(m.pipette_type, m.pipette_channels, m.pipette_version, m.oem_type)
        default = next(iter(spec.liquid_properties.values()))
        assert (default.min_volume, default.max_volume) == (p.min_ul, p.max_ul), name


@pytest.mark.sim
def test_approved_plan_runs_done_with_opentrons_simulator(bench):
    """The saved protocol passes Opentrons' own simulator, and the plan reaches DONE with the
    reader finding 50 uL per well (simulated). Run by hand here: the assistant never runs it."""
    pytest.importorskip("opentrons")
    client, _, _ = make_client(bench, good_draft())
    body = client.post("/api/assistant/drafts", json={"text": PROTOCOL_TEXT}).json()
    client.post(f"/api/assistant/drafts/{body['draft_id']}/approve", json={"approve": True})
    plan = load_plan(bench / "plans" / "dye_50ul.yaml").with_timing(retry_delay_s=0.0)
    drivers = make_drivers(ot2="sim", arm="fake", base_dir=bench, time_scale=0)
    result = Orchestrator(plan, drivers, runs_dir=bench / "runs").run()
    assert result.state == RunState.DONE, result
    assert result.qc_passed is True
    vols = drivers["ot2"].world.plate.volumes_ul
    assert len(vols) == 96 and all(abs(v - 50) < 1e-6 for v in vols.values())


@pytest.mark.sim
def test_p20_partial_plate_runs_done(bench):
    pytest.importorskip("opentrons")
    draft = good_draft(name="p20_col1", pipette="p20_single_gen2", labware=[
        {"slot": 1, "load_name": "corning_96_wellplate_360ul_flat"},
        {"slot": 2, "load_name": "opentrons_96_tiprack_20ul"},
        {"slot": 3, "load_name": "nest_12_reservoir_15ml"}],
        transfers=[{"source_slot": 3, "source_well": "A2", "dest_wells": [f"{r}1" for r in "ABCDEFGH"],
                    "volume_ul": 15, "new_tip": "always"}],
        read={"wavelength_nm": 600, "tolerance_pct": 20})
    # at 5 % the simulated reader's noise (~0.74 uL in this plate) would fail 15 uL wells: the validator says so
    noisy = check_draft(DraftPlan.model_validate({**draft, "read": {"tolerance_pct": 5}}))
    assert [i.level for i in noisy] == ["warning"] and "of runs would fail a 5 % check on 15 uL in 8 wells" in noisy[0].message
    client, _, _ = make_client(bench, draft)
    body = client.post("/api/assistant/drafts", json={"text": "15 uL into column 1"}).json()
    assert body["ok"] and body["issues"] == [], body["issues"]
    assert client.post(f"/api/assistant/drafts/{body['draft_id']}/approve", json={"approve": True}).status_code == 200
    plan = load_plan(bench / "plans" / "p20_col1.yaml").with_timing(retry_delay_s=0.0)
    drivers = make_drivers(ot2="sim", arm="fake", base_dir=bench, time_scale=0)
    result = Orchestrator(plan, drivers, runs_dir=bench / "runs").run()
    assert result.state == RunState.DONE and result.qc_passed is True
    vols = drivers["ot2"].world.plate.volumes_ul
    assert sorted(vols) == sorted(f"{r}1" for r in "ABCDEFGH") and all(abs(v - 15) < 1e-6 for v in vols.values())
