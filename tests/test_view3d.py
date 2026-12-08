"""The dashboard's 3D view of the MuJoCo bench: the scene the browser draws, the frames
pushed while the arm moves, and the recording kept for replay.

Every pose here is a simulation number (MuJoCo physics, metres).
"""

from __future__ import annotations

import base64
import gzip
import json
import math
import time

import numpy as np
import pytest
from fastapi.testclient import TestClient

from benchpilot.api.app import create_app
from benchpilot.api.runner import MOTION_SUFFIX, PlainBackend, RunManager

from conftest import PLAN_PATH

mujoco = pytest.importorskip("mujoco")

from benchpilot.sim import layout as L  # noqa: E402
from benchpilot.sim.view3d import FRAME_DT, MotionTap, dynamic_bodies, scene_for_browser, thin_mesh  # noqa: E402

ROOT = PLAN_PATH.parents[1]


@pytest.fixture(scope="module")
def scene():
    return scene_for_browser()


@pytest.fixture
def manager(tmp_path):
    m = RunManager(PlainBackend(), root=ROOT, runs_dir=tmp_path / "runs")
    yield m
    if m.busy:
        m.abort()
        m.wait(20)


@pytest.fixture
def client(manager):
    return TestClient(create_app(manager))


def plate_xyz(frame: list[float], scene: dict) -> np.ndarray:
    """The plate's position in one frame ([x y z qw qx qy qz] per moving body)."""
    k = [scene["bodies"][b]["name"] for b in scene["dynamic"]].index("plate")
    return np.array(frame[7 * k: 7 * k + 3])


# --- the scene ------------------------------------------------------------------------


def test_scene_lists_the_bench_and_which_bodies_move(scene):
    names = [b["name"] for b in scene["bodies"]]
    moving = {scene["bodies"][b]["name"] for b in scene["dynamic"]}
    assert {"shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "moving_jaw_so101_v1", "plate",
            "reader_tray"} <= moving
    assert not moving & {"world", "base", "ot2", "hotel", "reader"}  # these never move
    assert {"ot2", "hotel", "reader"} <= set(names)
    assert scene["simulated"] is True and scene["frame_dt"] == FRAME_DT
    geoms = {g["name"]: g for g in scene["geoms"] if g["name"]}
    # what MuJoCo's viewer shows: bench boxes, finger pads, wells; not the arm's collision shapes
    assert {"ot2_base", "plate_body", "reader_housing_top", "fixed_pad", "moving_pad"} <= set(geoms)
    assert "fixed_jaw_box1" not in geoms and "moving_jaw_sph_tip1" not in geoms
    assert len(scene["wells"]) == 96 and set(scene["wells"]) >= {"A1", "H12"}
    assert geoms["plate_body"]["type"] == "box"
    assert geoms["plate_body"]["size"] == pytest.approx([L.PLATE_X / 2, L.PLATE_Y / 2, L.PLATE_Z / 2], abs=1e-6)
    assert geoms["ot2_wall_left"]["rgba"][3] < 1  # the OT-2's frame is see-through, as in the viewer


def test_scene_meshes_decode_and_stay_the_right_size(scene):
    arm_meshes = [g for g in scene["geoms"] if g["type"] == "mesh"]
    assert len(arm_meshes) >= 15 and len(scene["meshes"]) >= 13
    total_faces = 0
    for mesh in scene["meshes"]:
        v = np.frombuffer(base64.b64decode(mesh["vertices"]), dtype="<f4").reshape(-1, 3)
        dt = "<u2" if mesh["index_type"] == "uint16" else "<u4"
        f = np.frombuffer(base64.b64decode(mesh["faces"]), dtype=dt).reshape(-1, 3)
        assert len(v) == mesh["n_vertices"] and len(f) == mesh["n_faces"] > 0
        assert f.max() < len(v)
        assert np.abs(v).max() < 0.2  # SO-101 parts are a few cm; metres, not millimetres
        total_faces += len(f)
    assert total_faces < 80_000  # thinned from ~350,000 for the browser
    assert len(json.dumps(scene)) < 3_000_000


def test_thin_mesh_keeps_the_shape():
    # a finely cut square plate, 50 x 50 mm: thinning merges vertices but keeps its outline
    n = 101
    xs, ys = np.meshgrid(np.linspace(0, 0.05, n), np.linspace(0, 0.05, n))
    v = np.stack([xs.ravel(), ys.ravel(), np.zeros(n * n)], axis=1)
    idx = np.arange(n * n).reshape(n, n)
    a, b, c, d = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel()
    f = np.concatenate([np.stack([a, b, d], 1), np.stack([a, d, c], 1)])
    tv, tf = thin_mesh(v, f, cell=0.002)
    assert len(tv) < len(v) / 10 and len(tf) < len(f) / 10
    assert tv[:, 0].min() < 0.001 and tv[:, 0].max() > 0.049  # still 50 mm across
    assert tf.max() < len(tv)


def test_static_body_poses_match_the_physics(scene):
    from benchpilot.sim.scene import build_model

    m = build_model()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    assert dynamic_bodies(m) == scene["dynamic"]
    for b, body in enumerate(scene["bodies"]):
        assert body["pos"] == pytest.approx(d.xpos[b].tolist(), abs=1e-6)


def test_motion_tap_frames_follow_the_plate():
    from benchpilot.sim.bench import Bench

    bench = Bench(start="park")
    tap = MotionTap(bench.m)
    f = tap.frame(bench.d)
    k = [bench.m.body(b).name for b in tap.bodies].index("plate")
    xyz = np.array(f["p"][7 * k: 7 * k + 3])
    assert xyz == pytest.approx(bench.d.xpos[bench.plate_body], abs=1e-4)
    q = f["p"][7 * k + 3: 7 * k + 7]
    assert math.isclose(sum(x * x for x in q), 1.0, abs_tol=1e-3)
    assert not tap.due(f["t"]) and tap.due(f["t"] + FRAME_DT)
    assert len(tap.wells(bench.m)["rgb"]) == 96


# --- live frames and the recording -----------------------------------------------------


def test_a_mujoco_run_pushes_frames_and_records_them(client, manager, scene):
    """The arm drops the plate on its second move (an injected fault): the frames show the
    plate on OT-2 slot 1, then falling; the recording holds every frame for replay."""
    with client.websocket_connect("/api/ws") as ws:
        hello = ws.receive_json()
        assert hello["bench"] is None  # nothing has moved yet on this server
        r = client.post("/api/runs", json={"plan": "water_run", "arm": "mujoco", "ot2": "fake",
                                           "faults": ["arm_ot2_to_reader:drop_plate"]})
        assert r.status_code == 202
        run_id = r.json()["run_id"]
        bench, wells = [], []
        while True:
            m = ws.receive_json()
            if m["type"] == "bench":
                assert m["run_id"] == run_id
                bench.append(m)
            elif m["type"] == "bench_wells":
                wells.append(m)
            elif m["type"] == "run_finished":
                break  # the run's last pose was pushed just before this
    # The push to the browser is limited to 30 a second of wall time, so on a fast computer
    # this quick run pushes only a few frames; the key frames (each move's end) always go.
    assert len(bench) >= 3
    times = [m["t"] for m in bench]
    assert times == sorted(times)
    # the plate started in the hotel and ended low down (dropped mid-carry)
    hotel = L.nests()["hotel"]
    first, last = plate_xyz(bench[0]["p"], scene), plate_xyz(bench[-1]["p"], scene)
    assert first[:2] == pytest.approx([hotel.x, hotel.y], abs=0.01)
    assert last[2] < 0.05  # down low, far below where the arm carries it (the hotel seat is 0.06 m up)
    # the fake OT-2 filled the wells: a colour update went out, with dye in every well
    assert wells and len(wells[-1]["rgb"]) == 96 and wells[-1]["rgb"][0][2] > wells[-1]["rgb"][0][0]

    rec = client.get(f"/api/runs/{run_id}/motion")
    assert rec.status_code == 200
    data = rec.json()
    assert data["bodies"] == [scene["bodies"][b]["name"] for b in scene["dynamic"]]
    assert data["wells_order"] == scene["wells"]
    frames = data["frames"]
    assert len(frames) >= len(bench)  # every frame is recorded; the push to the browser may skip some
    assert all(len(f) == 1 + 7 * len(data["bodies"]) for f in frames)
    sim_span = frames[-1][0] - frames[0][0]
    assert len(frames) >= 0.9 * sim_span / FRAME_DT
    assert data["wells"] and data["wells"][-1]["rgb"] == wells[-1]["rgb"]
    assert (manager.runs_dir / f"{run_id}{MOTION_SUFFIX}").is_file()
    with gzip.open(manager.runs_dir / f"{run_id}{MOTION_SUFFIX}", "rt") as f:
        assert json.load(f)["run_id"] == run_id
    # a page opened now gets the last pose straight away
    with client.websocket_connect("/api/ws") as ws:
        hello = ws.receive_json()
        assert hello["bench"]["run_id"] == run_id and hello["bench"]["frame"]["p"] == bench[-1]["p"]
        assert hello["bench"]["wells"] == wells[-1]["rgb"]


def test_arm_speed_paces_the_mujoco_arm(client, manager):
    """arm_speed 1 = real time: a move of ~16 simulated seconds takes about as long on the clock."""
    import time

    r = client.post("/api/runs", json={"plan": "water_run", "arm": "mujoco", "ot2": "fake", "arm_speed": 20,
                                       "faults": ["arm_ot2_to_reader:drop_plate"]})
    assert r.status_code == 202
    t0 = time.monotonic()
    assert manager.wait(60)
    wall = time.monotonic() - t0
    frames = client.get(f"/api/runs/{r.json()['run_id']}/motion").json()["frames"]
    sim = frames[-1][0] - frames[0][0]
    assert wall >= 0.8 * sim / 20  # not faster than 20x real time
    assert client.post("/api/runs", json={"plan": "water_run", "arm_speed": 0}).status_code == 422


def test_the_stand_in_arm_has_no_recording(client, manager):
    r = client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": 50})
    assert manager.wait(30)
    assert client.get(f"/api/runs/{r.json()['run_id']}/motion").status_code == 404
    assert client.get("/api/runs/..%2Fsecret/motion").status_code == 404


def test_scene_route(client, scene):
    r = client.get("/api/sim/scene")
    assert r.status_code == 200
    assert r.json()["dynamic"] == scene["dynamic"] and len(r.json()["meshes"]) == len(scene["meshes"])


# --- the centrifuge bench ------------------------------------------------------------------------


def test_centrifuge_scene_names_its_rotor_and_frames_carry_its_speed():
    from benchpilot.sim.bench import Bench
    from benchpilot.sim.view3d import MotionTap, scene_for_browser

    std, cf = scene_for_browser(), scene_for_browser(setup="centrifuge")
    assert std["setup"] == "standard" and std["rotor"] is None
    assert cf["setup"] == "centrifuge" and cf["rotor"] is not None
    names = [cf["bodies"][b]["name"] for b in cf["dynamic"]]
    rotor = cf["rotor"]
    assert names[rotor["dynamic_index"]] == "centrifuge_rotor"
    assert rotor["dynamic_index"] in rotor["carried"] and "centrifuge_lid" in names
    assert "rpm" not in MotionTap(Bench().m).frame(Bench().d)
    b = Bench(setup="centrifuge")
    tap = MotionTap(b.m)
    b.spin(600, 0.2)
    assert tap.frame(b.d)["rpm"] == pytest.approx(0, abs=1)  # back at rest after the spin
    b.rotor_mode, b.rotor_ref = "speed", 600 * 2 * math.pi / 60
    b._run(5)
    assert tap.frame(b.d)["rpm"] == pytest.approx(600, abs=5)


def test_scene_route_takes_the_setup(client):
    assert client.get("/api/sim/scene?setup=centrifuge").json()["setup"] == "centrifuge"
    assert client.get("/api/sim/scene").json()["setup"] == "standard"
    assert client.get("/api/sim/scene?setup=garage").status_code == 422


@pytest.mark.sim
def test_spin_plan_on_the_centrifuge_bench_through_the_api(client, manager):
    """setup auto: a plan with the centrifuge runs on the centrifuge bench; the frames say so
    and carry the rotor's measured speed, and so does the recording."""
    with client.websocket_connect("/api/ws") as ws:
        ws.receive_json()
        r = client.post("/api/runs", json={"plan": "water_spin_run", "arm": "mujoco", "ot2": "fake"})
        assert r.status_code == 202, r.json()
        assert r.json()["options"]["setup"] == "centrifuge"
        run_id = r.json()["run_id"]
        bench = []
        while True:
            m = ws.receive_json()
            if m["type"] == "bench":
                bench.append(m)
            elif m["type"] == "run_finished":
                assert m["run"]["state"] == "DONE", m
                break
    assert {m["setup"] for m in bench} == {"centrifuge"}
    data = client.get(f"/api/runs/{run_id}/motion").json()
    assert data["setup"] == "centrifuge" and len(data["rpm"]) == len(data["frames"])
    assert max(data["rpm"]) == pytest.approx(1000, abs=5)
    log = next(manager.runs_dir.glob(f"{run_id}.jsonl"))
    assert json.loads(log.read_text().splitlines()[0])["setup"] == "centrifuge"
    # and the stand-in arm can't be put on the centrifuge bench
    r = client.post("/api/runs", json={"plan": "water_spin_run", "arm": "fake", "setup": "centrifuge"})
    assert r.status_code == 400 and "MuJoCo arm" in json.dumps(r.json())


def test_a_new_run_waits_for_the_last_one_to_save_its_recording(client, manager):
    """Once a run reports finished, a new one starts at once, even while the last is still
    saving its 3D recording (over ROS 2 it waits a moment for frames on their way first)."""
    manager.motion_grace_s = 1.5
    r = client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake"})
    assert r.status_code == 202
    end = time.monotonic() + 30
    while not client.get("/api/runs/current").json()["finished"]:
        assert time.monotonic() < end
        time.sleep(0.02)
    assert manager.busy  # still in the grace time
    assert client.post("/api/runs/current/abort").status_code == 409  # nothing left to abort
    r = client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake"})
    assert r.status_code == 202, r.json()
    assert manager.wait(30)
