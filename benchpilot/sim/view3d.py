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
tray's slide. The OT-2's pipette and the reader's tray drive are drawn still,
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


def scene_for_browser(m: mujoco.MjModel | None = None) -> dict[str, Any]:
    """Everything the browser needs to draw the bench once. See the module's docstring.

    Each geom is placed in its body's frame (pos, quat as w x y z); a body that never
    moves comes with its world pose; a moving body's pose comes in every frame, in the
    order given by `dynamic`. Box and ellipsoid sizes are half sizes, a cylinder's and
    capsule's are (radius, half length) along the geom's own z, as in MuJoCo."""
    if m is None:
        return _cached_scene()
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
    return {
        "simulated": True,
        "units": "metres, z up (MuJoCo world frame); every number is a simulation number",
        "bodies": bodies,
        "dynamic": dyn,
        "geoms": geoms,
        "meshes": meshes,
        "wells": wells,
        "frame_dt": FRAME_DT,
        # a view from in front of the arm, a little to its left, looking at the work area
        "camera": {"pos": [-0.45, 0.55, 0.62], "target": [round((hotel.x + slot.x) / 2, 3), 0.0, 0.08]},
    }


@lru_cache(maxsize=1)
def _cached_scene() -> dict[str, Any]:
    from .scene import build_model

    return scene_for_browser(build_model())


class MotionTap:
    """Reads the moving bodies' poses out of a running bench, for the 3D view.

    frame(d) -> {"t": simulated seconds, "p": [x y z qw qx qy qz for each dynamic body]}
    wells(m) -> {"rgb": [[r, g, b] for each well, in the scene's well order]}
    """

    def __init__(self, m: mujoco.MjModel) -> None:
        self.bodies = dynamic_bodies(m)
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
        return {"t": round(float(d.time), 4), "p": [round(float(x), DECIMALS) for x in poses.ravel()]}

    def wells(self, m: mujoco.MjModel) -> dict[str, Any]:
        return {"rgb": [[round(float(c), 3) for c in m.geom_rgba[g][:3]] for g in self.well_geoms]}
