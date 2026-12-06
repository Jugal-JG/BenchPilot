"""How far apart two parts of the bench model are, or how deeply they overlap.
ALL NUMBERS ARE SIMULATION NUMBERS (metres; a negative distance is an overlap).

MuJoCo's contact list only sees parts that are allowed to collide, so a part that
is drawn but not collidable can be passed through without anyone noticing (that is
how the arm ended up inside the plate reader's housing in milestone 5). These checks
look at the shapes themselves, whatever their collision settings:

  * two simple shapes (box, sphere, capsule, cylinder): MuJoCo's mj_geomDistance
  * a mesh (the arm's drawn parts) against a box, cylinder or flat floor: every
    vertex of the mesh is tested, so a curved part such as the moving jaw is judged
    by its real shape. (mj_geomDistance would use the mesh's convex hull, which fills
    in the jaw's hook and reports overlaps that are not there.)

Limits: the mesh check tests vertices only, so a sharp box corner poking into the
middle of a large mesh face, between vertices, would be missed. The meshes here are
dense (sub-millimetre to a few millimetres between vertices) and the bench parts
are large flat boxes, so this does not matter at the 0.5 mm level the tests use.
"""

from __future__ import annotations

from typing import Iterable

import mujoco
import numpy as np

_BOX, _CYL, _PLANE, _MESH = (mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER,
                              mujoco.mjtGeom.mjGEOM_PLANE, mujoco.mjtGeom.mjGEOM_MESH)


def mesh_vertices(m: mujoco.MjModel, d: mujoco.MjData, g: int) -> np.ndarray:
    """World positions of a mesh geom's vertices."""
    mid = m.geom_dataid[g]
    a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    return m.mesh_vert[a:a + n] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]


def _signed_to_shape(m: mujoco.MjModel, d: mujoco.MjData, pts: np.ndarray, g: int) -> float | None:
    """Smallest signed distance from any point to a box / cylinder / plane geom (None: other shape)."""
    loc = (pts - d.geom_xpos[g]) @ d.geom_xmat[g].reshape(3, 3)  # points in the shape's own frame
    t = m.geom_type[g]
    if t == _BOX:
        h = m.geom_size[g]
        q = np.abs(loc) - h
        outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
        inside = np.minimum(q.max(axis=1), 0.0)  # <= 0: minus the depth to the nearest face
        return float((outside + inside).min())
    if t == _CYL:
        r, hz = m.geom_size[g][0], m.geom_size[g][1]
        q = np.stack([np.hypot(loc[:, 0], loc[:, 1]) - r, np.abs(loc[:, 2]) - hz], axis=1)
        outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
        inside = np.minimum(q.max(axis=1), 0.0)
        return float((outside + inside).min())
    if t == _PLANE:
        return float(loc[:, 2].min())
    return None


def signed_distance(m: mujoco.MjModel, d: mujoco.MjData, g1: int, g2: int, distmax: float = 0.05) -> float:
    """Signed distance between two geoms (metres, negative = overlapping), capped at distmax."""
    for a, b in ((g1, g2), (g2, g1)):
        if m.geom_type[a] == _MESH and m.geom_type[b] != _MESH:
            s = _signed_to_shape(m, d, mesh_vertices(m, d, a), b)
            if s is not None:
                return min(s, distmax)
    return float(mujoco.mj_geomDistance(m, d, int(g1), int(g2), distmax, None))


def _world_boxes(m: mujoco.MjModel, d: mujoco.MjData, g: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    box = m.geom_aabb[g]
    rot = d.geom_xmat[g].reshape(-1, 3, 3)
    centre = d.geom_xpos[g] + np.einsum("nij,nj->ni", rot, box[:, :3])
    half = np.einsum("nij,nj->ni", np.abs(rot), box[:, 3:])
    planes = m.geom_type[g] == _PLANE  # a floor has no useful bounding box: always check it
    half[planes] = np.inf
    return centre - half, centre + half


def overlaps(m: mujoco.MjModel, d: mujoco.MjData, geoms_a: Iterable[int], geoms_b: Iterable[int],
             tol: float = 0.0) -> list[tuple[float, int, int]]:
    """Every pair (a from geoms_a, b from geoms_b) overlapping by more than `tol` metres, as
    (depth in metres, a, b), deepest first. Pairs whose bounding boxes are apart are skipped."""
    ga, gb = np.asarray(list(geoms_a), int), np.asarray(list(geoms_b), int)
    if len(ga) == 0 or len(gb) == 0:
        return []
    lo_a, hi_a = _world_boxes(m, d, ga)
    lo_b, hi_b = _world_boxes(m, d, gb)
    near = np.all((lo_a[:, None, :] < hi_b[None]) & (lo_b[None] < hi_a[:, None, :]), axis=2)
    out = []
    for i, j in zip(*np.nonzero(near)):
        a, b = int(ga[i]), int(gb[j])
        # quick test first: MuJoCo's distance uses a mesh's convex hull, which contains the mesh,
        # so if even the hull is clear, the real shapes are too
        if mujoco.mj_geomDistance(m, d, a, b, 0.01, None) >= -tol:
            continue
        dist = signed_distance(m, d, a, b, distmax=0.01)
        if -dist > tol:
            out.append((-dist, a, b))
    return sorted(out, reverse=True)


def geom_label(m: mujoco.MjModel, g: int) -> str:
    """A readable name for a geom; unnamed ones (the arm's meshes) as body#index."""
    return m.geom(g).name or f"{m.body(m.geom_bodyid[g]).name}#{g}"
