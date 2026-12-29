"""
Offline multi-layer NavMesh bridge (v1.3.0) for AzurLua-WorldRadar / ChestRunner.

Reuses pre-baked multi-layer NavMesh `.npz` files (e.g. from AzurPromiliaCopilot
or local `navmesh/<plane>/navmesh.npz`) to provide:
  1. Fast (<15ms) multi-layer cave/overhang entry planning (`plan_cave_entry`)
     with open-sky landing lip + inner 3D waypoints, plus un-meshed tunnel corridors.
  2. Fast multi-layer cave exit planning (`plan_cave_exit`).
  3. Short-range bridge/cliff drop protection (`floor_ahead`), ported from APC `ground.py`.

Gracefully degrades (returns None) if `numpy` or `.npz` files are unavailable.
"""

from collections import deque
import json
import math
import os
import sys
import time

try:
    import numpy as np
except Exception:
    np = None


IS_FROZEN = getattr(sys, "frozen", False)
EXE_DIR = os.path.dirname(sys.executable) if IS_FROZEN else os.path.dirname(os.path.abspath(__file__))

WORLD_TO_PLANE = {
    100: 100000,   # 新芽山谷
    101: 101000,   # 弗利斯城邦
    200: 200000,   # 夏露露村
    701: 701001,
}

DEFAULT_SEARCH_ROOTS = (
    os.path.join(EXE_DIR, "navmesh"),
    r"E:\AzurPromiliaCopilot\assets\map",
    r"D:\AzurPromiliaCopilot\assets\map",
    r"C:\AzurPromiliaCopilot\assets\map",
)

# Verified un-meshed hollow-log / underground-cavern corridors (ported from APC world.py)
# (plane_id, target_x, target_z, target_y, match_tol_m, (mouth_x, mouth_z), mouth_y, [(wx, wz), ...])
TUNNEL_CORRIDORS = (
    # 雾叶密林 hollow fallen log (2610144)
    (
        100000, -697.07, -34.89, 126.2, 3.0,
        (-693.1, -45.9), 128.1,
        ((-694.9, -43.0), (-695.7, -39.5), (-696.4, -36.2)),
    ),
    # 丰饶谷地 underground cavern wumi (2500154)
    (
        101000, -60.81, 947.62, 259.6, 3.5,
        (-24.0, 930.0), 258.74,
        (
            (-31.0, 932.5), (-38.0, 934.0), (-45.0, 934.0),
            (-52.0, 934.5), (-57.5, 937.5), (-58.8, 944.0), (-59.2, 948.2),
        ),
    ),
    # 丰饶谷地 underground cavern chest (2500153)
    (
        101000, -55.40, 965.10, 260.5, 3.5,
        (-24.0, 930.0), 258.74,
        (
            (-31.0, 932.5), (-38.0, 934.0), (-45.0, 934.0),
            (-52.0, 934.5), (-57.5, 937.5), (-58.5, 945.0),
            (-58.0, 952.5), (-56.8, 959.5),
        ),
    ),
)

WATER_TAG = 1
BUCKET_M = 4.0


class LiteNavMesh:
    """Lightweight multi-layer NavMesh reader optimized for cave BFS & floor_ahead."""

    def __init__(self, npz_path, plane_id):
        t0 = time.perf_counter()
        data = np.load(npz_path)
        self.plane_id = int(plane_id)
        self.npz_path = npz_path
        self.vertices = np.asarray(data["vertices"], dtype=np.float64).reshape(-1, 2)
        self.triangles = np.asarray(data["triangles"], dtype=np.int64).reshape(-1, 3)
        self.tags = np.asarray(data["tags"], dtype=np.uint8)
        self.vertex_y = np.asarray(data["vertex_y"], dtype=np.float64) if "vertex_y" in data else None
        self.link_starts = np.asarray(data["link_starts"], dtype=np.int64)
        self.links = np.asarray(data["links"], dtype=np.int64)

        tv = self.vertices[self.triangles]  # (M, 3, 2)
        self.centres = tv.mean(axis=1)
        if self.vertex_y is not None:
            ty = self.vertex_y[self.triangles]  # (M, 3)
            self.centre_y = ty.mean(axis=1)
            self.tri_ymin = ty.min(axis=1)
            self.tri_ymax = ty.max(axis=1)
        else:
            self.centre_y = np.zeros(len(self.triangles), dtype=np.float64)
            self.tri_ymin = self.centre_y
            self.tri_ymax = self.centre_y

        # Spatial hash buckets (4m cells) over triangle AABBs
        mins = np.floor(tv.min(axis=1) / BUCKET_M).astype(np.int64)
        maxs = np.floor(tv.max(axis=1) / BUCKET_M).astype(np.int64)
        buckets = {}
        for tri_idx in range(len(self.triangles)):
            x0, z0 = int(mins[tri_idx, 0]), int(mins[tri_idx, 1])
            x1, z1 = int(maxs[tri_idx, 0]), int(maxs[tri_idx, 1])
            for bx in range(x0, x1 + 1):
                for bz in range(z0, z1 + 1):
                    key = (bx, bz)
                    lst = buckets.get(key)
                    if lst is None:
                        buckets[key] = [tri_idx]
                    else:
                        lst.append(tri_idx)
        self._buckets = buckets
        self.load_ms = (time.perf_counter() - t0) * 1000.0

    def candidates(self, pos_xz, radius=0.0):
        x, z = float(pos_xz[0]), float(pos_xz[1])
        r = float(radius)
        x0 = math.floor((x - r) / BUCKET_M)
        x1 = math.floor((x + r) / BUCKET_M)
        z0 = math.floor((z - r) / BUCKET_M)
        z1 = math.floor((z + r) / BUCKET_M)
        seen = set()
        out = []
        buckets = self._buckets
        for bx in range(x0, x1 + 1):
            for bz in range(z0, z1 + 1):
                lst = buckets.get((bx, bz))
                if not lst:
                    continue
                for tr in lst:
                    if tr not in seen:
                        seen.add(tr)
                        out.append(tr)
        return out

    def contains(self, tri, pos_xz):
        px, pz = float(pos_xz[0]), float(pos_xz[1])
        t = self.triangles[tri]
        ax, az = self.vertices[t[0]]
        bx, bz = self.vertices[t[1]]
        cx, cz = self.vertices[t[2]]
        d1 = (px - bx) * (az - bz) - (ax - bx) * (pz - bz)
        d2 = (px - cx) * (bz - cz) - (bx - cx) * (pz - cz)
        d3 = (px - ax) * (cz - az) - (cx - ax) * (pz - az)
        eps = 1e-5
        has_neg = (d1 < -eps) or (d2 < -eps) or (d3 < -eps)
        has_pos = (d1 > eps) or (d2 > eps) or (d3 > eps)
        return not (has_neg and has_pos)

    def height(self, tri, pos_xz):
        if self.vertex_y is None:
            return 0.0
        t = self.triangles[tri]
        ax, az = self.vertices[t[0]]
        bx, bz = self.vertices[t[1]]
        cx, cz = self.vertices[t[2]]
        px, pz = float(pos_xz[0]), float(pos_xz[1])
        det = (bz - cz) * (ax - cx) + (cx - bx) * (az - cz)
        if abs(det) < 1e-9:
            return float(self.centre_y[tri])
        w0 = ((bz - cz) * (px - cx) + (cx - bx) * (pz - cz)) / det
        w1 = ((cz - az) * (px - cx) + (ax - cx) * (pz - cz)) / det
        w2 = 1.0 - w0 - w1
        y = (
            w0 * float(self.vertex_y[t[0]])
            + w1 * float(self.vertex_y[t[1]])
            + w2 * float(self.vertex_y[t[2]])
        )
        lo = float(self.tri_ymin[tri])
        hi = float(self.tri_ymax[tri])
        if y < lo:
            return lo
        if y > hi:
            return hi
        return y

    def has_roof_above(self, pos_xz, y, radius=1.2, min_above=4.0):
        y = float(y)
        for tr in self.candidates(pos_xz, radius=radius):
            if float(self.tri_ymax[tr]) <= y + min_above:
                continue
            if radius <= 0.1 and not self.contains(tr, pos_xz):
                continue
            if self.height(tr, pos_xz) > y + min_above:
                return True
        return False

    def dry_floors_at(self, pos_xz):
        out = []
        for tr in self.candidates(pos_xz, radius=0.0):
            if int(self.tags[tr]) != WATER_TAG and self.contains(tr, pos_xz):
                out.append(self.height(tr, pos_xz))
        return out

    def floor_ahead(self, start_xz, heading_deg, metres=5.0, height=None):
        """
        Port of APC `ground.py:floor_ahead`.
        Returns metres along `heading_deg` on the same continuous dry floor
        before hitting a cliff drop, bridge edge, water, or layer discontinuity.
        """
        STEP = 0.5
        RISE = 0.5
        GAP = 2.5
        SLOPE = 0.35
        START = 1.5
        SIDE = 0.8

        turn = math.radians(float(heading_deg))
        ahead = (math.sin(turn), math.cos(turn))
        side = (math.cos(turn), -math.sin(turn))
        steps = max(1, math.ceil(float(metres) / STEP))
        free = float(metres)
        sx, sz = float(start_xz[0]), float(start_xz[1])

        for beside in (0.0, -SIDE, SIDE):
            last = None if height is None else float(height)
            reached = 0.0
            most = START
            for n in range(steps + 1):
                gone = min(n * STEP, float(metres))
                if gone - reached > GAP + STEP:
                    break
                pt = (sx + ahead[0] * gone + side[0] * beside, sz + ahead[1] * gone + side[1] * beside)
                floors = self.dry_floors_at(pt)
                if not floors:
                    continue
                if last is None:
                    if max(floors) - min(floors) > RISE:
                        return 0.0
                    last = floors[0]
                near = min(floors, key=lambda y: abs(y - last))
                if abs(near - last) <= most + SLOPE * (gone - reached):
                    last, reached, most = near, gone, RISE
            free = min(free, reached)
            if free <= 0.0:
                break
        return free


def _simplify_3d_waypoints(pts, min_step=4.0):
    if len(pts) <= 2:
        return pts
    out = [pts[0]]
    for pt in pts[1:-1]:
        if math.dist(out[-1], pt) >= min_step:
            out.append(pt)
    if math.dist(out[-1], pts[-1]) >= 1.5:
        out.append(pts[-1])
    else:
        out[-1] = pts[-1]
    return out


class NavMeshBridge:
    """Lazy-loading multi-layer NavMesh planner with graceful fallback."""

    def __init__(self, search_roots=None, custom_entries_path=None):
        self.search_roots = tuple(search_roots or DEFAULT_SEARCH_ROOTS)
        self.custom_entries_path = custom_entries_path or os.path.join(EXE_DIR, "cave_entries.json")
        self._meshes = {}       # plane_id -> LiteNavMesh or None
        self._custom_entries = self._load_custom_entries()

    def _load_custom_entries(self):
        try:
            if os.path.exists(self.custom_entries_path):
                with open(self.custom_entries_path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if isinstance(data, list):
                    return data
        except Exception:
            pass
        return []

    def _resolve_plane_id(self, world_id):
        if world_id is None:
            return None
        wid = int(world_id)
        if wid in WORLD_TO_PLANE:
            return WORLD_TO_PLANE[wid]
        if wid >= 100000:
            return wid
        return wid * 1000

    def get_mesh(self, world_id):
        if np is None:
            return None
        plane_id = self._resolve_plane_id(world_id)
        if plane_id is None:
            return None
        if plane_id in self._meshes:
            return self._meshes[plane_id]
        for root in self.search_roots:
            cand = os.path.join(root, str(plane_id), "navmesh.npz")
            if os.path.isfile(cand):
                try:
                    mesh = LiteNavMesh(cand, plane_id)
                    self._meshes[plane_id] = mesh
                    return mesh
                except Exception:
                    break
        self._meshes[plane_id] = None
        return None

    def _match_tunnel_corridor(self, plane_id, goal_xyz):
        gx, gy, gz = float(goal_xyz[0]), float(goal_xyz[1]), float(goal_xyz[2])
        # Check user custom entries first
        for item in self._custom_entries:
            try:
                if int(item.get("plane", 0)) != plane_id:
                    continue
                tx, ty, tz = item["target"]
                tol = float(item.get("tol", 4.0))
                if math.hypot(gx - tx, gz - tz) <= tol and abs(gy - ty) <= 4.5:
                    wps = [tuple(map(float, p)) for p in item.get("waypoints", [])]
                    if wps:
                        return wps, "custom_cave_entry"
            except Exception:
                continue
        # Check built-in verified corridors
        for pid, tx, tz, ty, tol, mouth_xy, mouth_y, corridor in TUNNEL_CORRIDORS:
            if pid == plane_id and math.hypot(gx - tx, gz - tz) <= tol and abs(gy - ty) <= 4.5:
                wps = [(float(mouth_xy[0]), float(mouth_y) + 2.2, float(mouth_xy[1]))]
                for wx, wz in corridor:
                    wps.append((float(wx), float(gy) + 1.4, float(wz)))
                wps.append((gx, gy + 1.5, gz))
                return wps, "tunnel_corridor"
        return None, ""

    def _bfs_open_sky_path(self, mesh, start_xyz, max_dist=75.0, max_tris=1400):
        sx, sy, sz = float(start_xyz[0]), float(start_xyz[1]), float(start_xyz[2])
        pos = (sx, sz)
        cands = mesh.candidates(pos, radius=3.8)
        start_tri = None
        unmeshed = False
        if cands:
            best_tr = min(cands, key=lambda tr: abs(mesh.height(tr, pos) - sy))
            if abs(mesh.height(best_tr, pos) - sy) <= 4.0:
                start_tri = best_tr
        if start_tri is None:
            wide = []
            for tr in mesh.candidates(pos, radius=min(max_dist, 36.0)):
                cx, cz = float(mesh.centres[tr, 0]), float(mesh.centres[tr, 1])
                cy = float(mesh.centre_y[tr])
                if abs(cy - sy) <= 5.0:
                    wide.append((math.hypot(cx - sx, cz - sz), tr))
            if not wide:
                return None, False
            wide.sort(key=lambda x: x[0])
            start_tri = wide[0][1]
            unmeshed = True

        seen = {start_tri}
        parent = {start_tri: None}
        q = deque([start_tri])
        open_lips = []

        while q and len(seen) < max_tris:
            tri = q.popleft()
            cx, cz = float(mesh.centres[tri, 0]), float(mesh.centres[tri, 1])
            cy = float(mesh.centre_y[tri])
            d = math.hypot(cx - sx, cz - sz)
            if d > max_dist:
                continue
            if abs(cy - sy) > 22.0:
                continue

            if not mesh.has_roof_above((cx, cz), cy, radius=1.2, min_above=4.0):
                clear_25 = not mesh.has_roof_above((cx, cz), cy, radius=2.5, min_above=4.2)
                clear_35 = clear_25 and (not mesh.has_roof_above((cx, cz), cy, radius=3.5, min_above=4.5))
                open_lips.append((not clear_35, not clear_25, d, tri, (cx, cy, cz)))
                if clear_35 and len(open_lips) >= 12:
                    break

            for k in range(int(mesh.link_starts[tri]), int(mesh.link_starts[tri + 1])):
                nb = int(mesh.links[k])
                if nb in seen:
                    continue
                ny = float(mesh.centre_y[nb])
                if abs(ny - cy) <= 4.0 and abs(ny - sy) <= 22.0:
                    seen.add(nb)
                    parent[nb] = tri
                    q.append(nb)

        if not open_lips:
            return None, unmeshed
        open_lips.sort(key=lambda item: item[:3])
        _, _, _, lip_tri, _ = open_lips[0]

        # Reconstruct from start_tri -> lip_tri
        chain = []
        cur = lip_tri
        while cur is not None:
            cx, cz = float(mesh.centres[cur, 0]), float(mesh.centres[cur, 1])
            cy = float(mesh.centre_y[cur])
            chain.append((cx, cy + 1.6, cz))
            cur = parent.get(cur)
        chain.reverse()
        return chain, unmeshed

    def plan_cave_entry(self, world_id, goal_xyz):
        """
        Plan 3D waypoints from nearest open-sky cave mouth INTO `goal_xyz`.
        Returns `(waypoints_list, source_tag)` or `(None, "")`.
        """
        plane_id = self._resolve_plane_id(world_id)
        if plane_id is None:
            return None, ""
        corridor, tag = self._match_tunnel_corridor(plane_id, goal_xyz)
        if corridor:
            return corridor, tag

        mesh = self.get_mesh(world_id)
        if mesh is None:
            return None, ""

        gx, gy, gz = float(goal_xyz[0]), float(goal_xyz[1]), float(goal_xyz[2])
        chain, unmeshed = self._bfs_open_sky_path(mesh, (gx, gy, gz))
        if not chain:
            return None, ""

        # Reverse so waypoints go: open-sky cave lip -> ... -> goal
        rev = list(reversed(chain))
        lx, ly, lz = rev[0]
        rev[0] = (lx, ly + 1.8, lz)  # Slightly elevated landing lip above cave mouth
        if math.dist(rev[-1], (gx, gy + 1.5, gz)) >= 2.0:
            rev.append((gx, gy + 1.5, gz))
        wps = _simplify_3d_waypoints(rev, min_step=4.5)
        tag = "navmesh_unmeshed_lip" if unmeshed else "navmesh_lip"
        return wps, tag

    def plan_cave_exit(self, world_id, start_xyz):
        """
        Plan 3D waypoints from `start_xyz` inside a cave OUT to nearest open-sky mouth.
        Returns `(waypoints_list, source_tag)` or `(None, "")`.
        """
        mesh = self.get_mesh(world_id)
        if mesh is None:
            return None, ""
        chain, _ = self._bfs_open_sky_path(mesh, start_xyz)
        if not chain or len(chain) < 2:
            return None, ""
        wps = _simplify_3d_waypoints(chain[1:], min_step=4.5)
        if wps:
            lx, ly, lz = wps[-1]
            wps[-1] = (lx, ly + 3.5, lz)
        return wps, "navmesh_exit"

    def floor_ahead(self, world_id, pos_xz, heading_deg, metres=5.0, height=None):
        """Return safe floor distance ahead (metres), or None if NavMesh unavailable."""
        mesh = self.get_mesh(world_id)
        if mesh is None:
            return None
        return mesh.floor_ahead(pos_xz, heading_deg, metres=metres, height=height)


_BRIDGE_SINGLETON = None


def get_navmesh_bridge():
    global _BRIDGE_SINGLETON
    if _BRIDGE_SINGLETON is None:
        _BRIDGE_SINGLETON = NavMeshBridge()
    return _BRIDGE_SINGLETON
