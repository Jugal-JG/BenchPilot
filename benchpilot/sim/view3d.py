"""The MuJoCo bench for the dashboard's 3D view (simulation only).

The browser draws the bench itself (three.js) and the server only tells it where
things are, so nothing has to render pictures on the server (no OpenGL needed in
WSL) and very little goes over the WebSocket:

  scene_for_browser()   once per page: every drawn part of the bench (boxes,
                        cylinders, the arm's meshes), the parts that never move
                        already in place, and which bodies move
  MotionTap.frame()     ~30 times a second of simulated time: where each moving
                        body is (the arm's links, the plate, the reader tray)
  MotionTap.wells()     when the OT-2 fills the plate: each well's colour

What is drawn is what MuJoCo's own viewer draws (geom groups 0 to 2): the arm's
detailed meshes, not its simpler collision shapes. The meshes are thinned for the
browser by merging vertices closer than MESH_CELL (1 mm); the physics never uses
the thinned copy.

Only the bodies the physics moves are animated: the arm, the plate and the reader
tray's slide, and on the "centrifuge" bench the arm's rail, the centrifuge's rotor and
its lid. A rotor at 1000 rpm turns 200 degrees between two frames, so the frames carry
its measured speed ("rpm") and the browser draws it turning slower than it does, saying
so, rather than showing the strobe effect a camera would. The OT-2's pipette and the reader's tray drive are drawn still,
because the physics only steps while the arm is moving.

ALL POSITIONS ARE SIMULATION NUMBERS (metres, MuJoCo's world frame, z up).
"""

from __future__ import annotations

import base64
import math
from functools import lru_cache
from typing import Any

import mujoco
import numpy as np

from . import layout as L

#: Geom groups MuJoCo's viewer shows by default; 3 = the arm's collision shapes, 4 = hidden.
VISIBLE_GROUPS = (0, 1, 2)
#: m: vertices closer than this are merged when thinning a mesh for the browser.
MESH_CELL = 0.001
#: s of simulated time between two frames sent to the browser (30 per simulated second).
FRAME_DT = 1.0 / 30.0
#: decimals kept in a frame: 0.01 mm in position and 1e-5 in a quaternion.
DECIMALS = 5

_TYPES = {
    mujoco.mjtGeom.mjGEOM_PLANE: "plane",
    mujoco.mjtGeom.mjGEOM_SPHERE: "sphere",
    mujoco.mjtGeom.mjGEOM_CAPSULE: "capsule",
    mujoco.mjtGeom.mjGEOM_ELLIPSOID: "ellipsoid",
    mujoco.mjtGeom.mjGEOM_CYLINDER: "cylinder",
    mujoco.mjtGeom.mjGEOM_BOX: "box",
    mujoco.mjtGeom.mjGEOM_MESH: "mesh",
}


def dynamic_bodies(m: mujoco.MjModel) -> list[int]:
    """Bodies that can move: those with a joint on themselves or on any body above them."""
    out = []
    for b in range(1, m.nbody):
        k = b
        while k > 0:
            if m.body_jntnum[k] > 0:
                out.append(b)
                break
            k = m.body_parentid[k]
    return out


def thin_mesh(vertices: np.ndarray, faces: np.ndarray, cell: float = MESH_CELL) -> tuple[np.ndarray, np.ndarray]:
    """Merge vertices that fall in the same `cell`-sized cube (each becomes their average)
    and drop the triangles that collapse. A simple, fast way to make a 3D-printing mesh
    light enough for a browser; the shape stays within about one cell of the original."""
    v = np.asarray(vertices, dtype=np.float64)
    f = np.asarray(faces, dtype=np.int64)
    if len(v) == 0 or len(f) == 0:
        return v.astype(np.float32), f.astype(np.uint32)
    keys = np.floor(v / cell).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    count = np.bincount(inv)
    merged = np.stack([np.bincount(inv, weights=v[:, k]) / count for k in range(3)], axis=1)
    nf = inv[f]
    keep = (nf[:, 0] != nf[:, 1]) & (nf[:, 1] != nf[:, 2]) & (nf[:, 0] != nf[:, 2])
    nf = nf[keep]
    _, first = np.unique(np.sort(nf, axis=1), axis=0, return_index=True)  # the same triangle twice
    nf = nf[np.sort(first)]
    return merged.astype(np.float32), nf.astype(np.uint32)


def _b64(a: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode("ascii")


def _r(values: Any, digits: int = 6) -> list[float]:
    return [round(float(x), digits) for x in np.asarray(values).ravel()]


def scene_for_browser(m: mujoco.MjModel | None = None, setup: str = "standard") -> dict[str, Any]:
    """Everything the browser needs to draw the bench once. See the module's docstring.

    Each geom is placed in its body's frame (pos, quat as w x y z); a body that never
    moves comes with its world pose; a moving body's pose comes in every frame, in the
    order given by `dynamic`. Box and ellipsoid sizes are half sizes, a cylinder's and
    capsule's are (radius, half length) along the geom's own z, as in MuJoCo.

    setup: the bench (sim/layout.py) when m is None; with m, it only labels the scene."""
    if m is None:
        return _cached_scene(L.check_setup(setup))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    dyn = dynamic_bodies(m)
    bodies = [{"name": m.body(b).name or f"body{b}", "dynamic": b in dyn,
               "pos": _r(d.xpos[b]), "quat": _r(d.xquat[b])} for b in range(m.nbody)]
    geoms: list[dict[str, Any]] = []
    meshes: list[dict[str, Any]] = []
    mesh_index: dict[int, int] = {}
    wells: list[str] = []
    for g in range(m.ngeom):
        if int(m.geom_group[g]) not in VISIBLE_GROUPS:
            continue
        kind = _TYPES.get(int(m.geom_type[g]))
        if kind is None:
            continue
        name = m.geom(g).name
        mat = int(m.geom_matid[g])
        rgba = m.mat_rgba[mat] if mat >= 0 and kind != "plane" else m.geom_rgba[g]
        entry: dict[str, Any] = {"name": name, "body": int(m.geom_bodyid[g]), "type": kind,
                                 "size": _r(m.geom_size[g]), "pos": _r(m.geom_pos[g]), "quat": _r(m.geom_quat[g]),
                                 "rgba": _r(rgba, 3)}
        if kind == "mesh":
            k = int(m.geom_dataid[g])
            if k not in mesh_index:
                va, vn = m.mesh_vertadr[k], m.mesh_vertnum[k]
                fa, fn = m.mesh_faceadr[k], m.mesh_facenum[k]
                verts, faces = thin_mesh(m.mesh_vert[va:va + vn], m.mesh_face[fa:fa + fn])
                small = len(verts) < 65536
                mesh_index[k] = len(meshes)
                meshes.append({"name": m.mesh(k).name, "n_vertices": int(len(verts)), "n_faces": int(len(faces)),
                               "vertices": _b64(verts.astype("<f4")),
                               "index_type": "uint16" if small else "uint32",
                               "faces": _b64(faces.astype("<u2" if small else "<u4"))})
            entry["mesh"] = mesh_index[k]
        if name.startswith("well_"):
            entry["well"] = name[5:]
            wells.append(name[5:])
        geoms.append(entry)
    hotel, slot = L.nests()["hotel"], L.nests()["ot2_slot_1"]
    rotor = _rotor_info(m, dyn)
    cam = {"pos": [-0.45, 0.55, 0.62], "target": [round((hotel.x + slot.x) / 2, 3), 0.0, 0.08]}
    if rotor is not None:  # step back to take in the centrifuge too, beside the hotel
        cam = {"pos": [-0.62, 0.78, 0.78], "target": [-0.08, 0.06, 0.06]}
    return {
        "simulated": True,
        "setup": setup,
        "units": "metres, z up (MuJoCo world frame); every number is a simulation number",
        "bodies": bodies,
        "dynamic": dyn,
        "geoms": geoms,
        "meshes": meshes,
        "wells": wells,
        "frame_dt": FRAME_DT,
        # a view from in front of the arm, a little to its left, looking at the work area
        "camera": cam,
        # the centrifuge's rotor (centrifuge bench only): which dynamic body it is and the
        # axis it turns about, so the browser can draw a fast rotor slowed down
        "rotor": rotor,
    }


def _rotor_info(m: mujoco.MjModel, dyn: list[int]) -> dict[str, Any] | None:
    from .scene import ROTOR_JOINT

    j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, ROTOR_JOINT)
    if j < 0:
        return None
    body = int(m.jnt_bodyid[j])
    carried = [k for k, b in enumerate(dyn) if _under(m, b, body)]  # the rotor and what is fixed to it
    return {"dynamic_index": dyn.index(body), "carried": carried, "center": _r(L.ROTOR_CENTER),
            "axis": [0.0, 0.0, 1.0], "radius": L.ROTOR_R, "plate_reach": L.ROTOR_R + 0.02}


def _under(m: mujoco.MjModel, b: int, top: int) -> bool:
    while b > 0:
        if b == top:
            return True
        b = int(m.body_parentid[b])
    return False


@lru_cache(maxsize=2)
def _cached_scene(setup: str) -> dict[str, Any]:
    from .scene import build_model

    return scene_for_browser(build_model(setup), setup)


class MotionTap:
    """Reads the moving bodies' poses out of a running bench, for the 3D view.

    frame(d) -> {"t": simulated seconds, "p": [x y z qw qx qy qz for each dynamic body]}
                (+ "rpm": the centrifuge rotor's measured speed, on the centrifuge bench)
    wells(m) -> {"rgb": [[r, g, b] for each well, in the scene's well order]}
    """

    def __init__(self, m: mujoco.MjModel) -> None:
        from .scene import ROTOR_JOINT

        self.bodies = dynamic_bodies(m)
        j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, ROTOR_JOINT)
        self.rotor_vadr = int(m.jnt_dofadr[j]) if j >= 0 else None
        self.well_geoms = [g for g in range(m.ngeom) if m.geom(g).name.startswith("well_")
                           and int(m.geom_group[g]) in VISIBLE_GROUPS]
        self.last_t = -math.inf

    def due(self, t: float) -> bool:
        """Is a frame due at simulated time t (one every FRAME_DT)?"""
        return t - self.last_t >= FRAME_DT - 1e-9 or t < self.last_t - 1e-3  # t going back: a fresh bench

    def frame(self, d: mujoco.MjData) -> dict[str, Any]:
        self.last_t = float(d.time)
        b = self.bodies
        poses = np.concatenate([d.xpos[b], d.xquat[b]], axis=1)
        out = {"t": round(float(d.time), 4), "p": [round(float(x), DECIMALS) for x in poses.ravel()]}
        if self.rotor_vadr is not None:
            out["rpm"] = round(float(d.qvel[self.rotor_vadr]) * 60 / (2 * math.pi), 1)
        return out

    def wells(self, m: mujoco.MjModel) -> dict[str, Any]:
        return {"rgb": [[round(float(c), 3) for c in m.geom_rgba[g][:3]] for g in self.well_geoms]}
