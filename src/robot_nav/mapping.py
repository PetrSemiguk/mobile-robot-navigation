"""Scene scanner: builds a 2-D occupancy grid from CoppeliaSim geometry.

Every shape outside the robot's own subtree is queried, its triangle mesh is
sliced to the robot's height band and rasterised into a boolean grid. Shapes
without a mesh fall back to their oriented bounding box footprint.
"""

import logging
import math

import numpy as np

from .config import (BIG_FOOTPRINT_FRAC, MAP_MARGIN, RESOLUTION,
                     ROBOT_RADIUS_DEFAULT, Z_BAND)

log = logging.getLogger(__name__)


class SceneMapper:

    def __init__(self, sim, robot_root):
        self.sim = sim
        self.robot_root = robot_root
        self.resolution = RESOLUTION
        self.origin = np.array([-2.0, -2.0])
        self.dim = 80
        self.grid = np.zeros((self.dim, self.dim), dtype=bool)
        self.robot_radius = ROBOT_RADIUS_DEFAULT

    def _robot_tree(self):
        try:
            return set(self.sim.getObjectsInTree(self.robot_root,
                                                 self.sim.handle_all, 0))
        except Exception:
            return {self.robot_root}

    def _shape_matrix(self, h):
        m = self.sim.getObjectMatrix(h, self.sim.handle_world)
        return np.array([[m[0], m[1], m[2], m[3]],
                         [m[4], m[5], m[6], m[7]],
                         [m[8], m[9], m[10], m[11]],
                         [0.0, 0.0, 0.0, 1.0]])

    def _bbox_local(self, h):
        s = self.sim
        lo = [s.getObjectFloatParam(h, s.objfloatparam_objbbox_min_x),
              s.getObjectFloatParam(h, s.objfloatparam_objbbox_min_y),
              s.getObjectFloatParam(h, s.objfloatparam_objbbox_min_z)]
        hi = [s.getObjectFloatParam(h, s.objfloatparam_objbbox_max_x),
              s.getObjectFloatParam(h, s.objfloatparam_objbbox_max_y),
              s.getObjectFloatParam(h, s.objfloatparam_objbbox_max_z)]
        return np.array(lo), np.array(hi)

    def _shape_triangles_world(self, h):
        try:
            verts, inds, _ = self.sim.getShapeMesh(h)
        except Exception:
            return None
        v = np.array(verts, dtype=float).reshape(-1, 3)
        idx = np.array(inds, dtype=int).reshape(-1, 3)
        M = self._shape_matrix(h)
        vh = np.hstack([v, np.ones((v.shape[0], 1))])
        vw = (vh @ M.T)[:, :3]
        return vw[idx]

    def _world_to_cell(self, x, y):
        c = int((x - self.origin[0]) / self.resolution)
        r = int((y - self.origin[1]) / self.resolution)
        return r, c

    def cell_to_world(self, r, c):
        x = self.origin[0] + (c + 0.5) * self.resolution
        y = self.origin[1] + (r + 0.5) * self.resolution
        return x, y

    def _fill_triangle(self, tri2d):
        (x0, y0), (x1, y1), (x2, y2) = tri2d
        r_lo, c_lo = self._world_to_cell(min(x0, x1, x2), min(y0, y1, y2))
        r_hi, c_hi = self._world_to_cell(max(x0, x1, x2), max(y0, y1, y2))
        r_lo, c_lo = max(r_lo, 0), max(c_lo, 0)
        r_hi = min(r_hi, self.dim - 1)
        c_hi = min(c_hi, self.dim - 1)
        if r_hi < r_lo or c_hi < c_lo:
            return
        cs = np.arange(c_lo, c_hi + 1)
        rs = np.arange(r_lo, r_hi + 1)
        X = self.origin[0] + (cs + 0.5) * self.resolution
        Y = self.origin[1] + (rs + 0.5) * self.resolution
        XX, YY = np.meshgrid(X, Y)
        d0 = (x1 - x0) * (YY - y0) - (y1 - y0) * (XX - x0)
        d1 = (x2 - x1) * (YY - y1) - (y2 - y1) * (XX - x1)
        d2 = (x0 - x2) * (YY - y2) - (y0 - y2) * (XX - x2)
        eps = self.resolution * 0.75
        inside = ((d0 >= -eps) & (d1 >= -eps) & (d2 >= -eps)) | \
                 ((d0 <= eps) & (d1 <= eps) & (d2 <= eps))
        self.grid[r_lo:r_hi + 1, c_lo:c_hi + 1] |= inside

    def _fill_polygon(self, pts):
        pts = np.asarray(pts, dtype=float)
        r_lo, c_lo = self._world_to_cell(pts[:, 0].min(), pts[:, 1].min())
        r_hi, c_hi = self._world_to_cell(pts[:, 0].max(), pts[:, 1].max())
        r_lo, c_lo = max(r_lo, 0), max(c_lo, 0)
        r_hi = min(r_hi, self.dim - 1)
        c_hi = min(c_hi, self.dim - 1)
        if r_hi < r_lo or c_hi < c_lo:
            return
        cs = np.arange(c_lo, c_hi + 1)
        rs = np.arange(r_lo, r_hi + 1)
        X = self.origin[0] + (cs + 0.5) * self.resolution
        Y = self.origin[1] + (rs + 0.5) * self.resolution
        XX, YY = np.meshgrid(X, Y)
        inside = np.ones_like(XX, dtype=bool)
        n = len(pts)
        for i in range(n):
            x0, y0 = pts[i]
            x1, y1 = pts[(i + 1) % n]
            inside &= ((x1 - x0) * (YY - y0) - (y1 - y0) * (XX - x0)) \
                >= -self.resolution
        self.grid[r_lo:r_hi + 1, c_lo:c_hi + 1] |= inside

    def scan(self):
        sim = self.sim
        robot_tree = self._robot_tree()
        try:
            shapes = sim.getObjectsInTree(sim.handle_scene,
                                          sim.object_shape_type, 0)
        except Exception as e:
            return f"scene scan failed: {e}"
        shapes = [h for h in shapes if h not in robot_tree]

        respondable = []
        for h in shapes:
            try:
                if sim.getObjectInt32Param(
                        h, sim.shapeintparam_respondable):
                    respondable.append(h)
            except Exception:
                pass
        if respondable:
            shapes = respondable

        corners_all = []
        per_shape = []
        for h in shapes:
            try:
                lo, hi = self._bbox_local(h)
                M = self._shape_matrix(h)
            except Exception:
                continue
            cs = np.array([[x, y, z, 1.0]
                           for x in (lo[0], hi[0])
                           for y in (lo[1], hi[1])
                           for z in (lo[2], hi[2])])
            cw = (cs @ M.T)[:, :3]
            per_shape.append((h, cw))
            corners_all.append(cw)
        if not corners_all:
            return "no shapes found in the scene"
        allc = np.vstack(corners_all)
        lo_xy = allc[:, :2].min(axis=0) - MAP_MARGIN
        hi_xy = allc[:, :2].max(axis=0) + MAP_MARGIN
        size = float(max(hi_xy[0] - lo_xy[0], hi_xy[1] - lo_xy[1]))
        center = (lo_xy + hi_xy) / 2.0
        self.origin = center - size / 2.0
        self.dim = max(int(math.ceil(size / self.resolution)), 20)
        self.grid = np.zeros((self.dim, self.dim), dtype=bool)

        try:
            lo, hi = self._bbox_local(self.robot_root)
            self.robot_radius = max(
                0.12, 0.5 * math.hypot(hi[0] - lo[0], hi[1] - lo[1]))
        except Exception:
            self.robot_radius = ROBOT_RADIUS_DEFAULT

        used_mesh = used_bbox = skipped = 0
        map_area_cells = self.dim * self.dim
        for h, cw in per_shape:
            zmin, zmax = float(cw[:, 2].min()), float(cw[:, 2].max())
            if zmax < Z_BAND[0] or zmin > Z_BAND[1]:
                continue
            tris = self._shape_triangles_world(h)
            if tris is not None and len(tris):
                zt = tris[:, :, 2]
                keep = (zt.max(axis=1) >= Z_BAND[0]) & \
                       (zt.min(axis=1) <= Z_BAND[1])
                for tri in tris[keep]:
                    self._fill_triangle(tri[:, :2])
                used_mesh += 1
                continue
            hull = cw[:, :2]
            area_frac = ((hull[:, 0].max() - hull[:, 0].min()) *
                         (hull[:, 1].max() - hull[:, 1].min())) / \
                (map_area_cells * self.resolution ** 2)
            if area_frac > BIG_FOOTPRINT_FRAC:
                log.info(f"shape {h}: bbox covers {area_frac:.0%} of the map, "
                   f"skipped (mark manually if it matters)")
                skipped += 1
                continue
            rect = self._footprint_rect(cw)
            self._fill_polygon(rect)
            used_bbox += 1

        occ = int(self.grid.sum())
        return (f"map {self.dim}x{self.dim} @ {self.resolution} m, "
                f"robot R={self.robot_radius:.2f} m | shapes: "
                f"{used_mesh} mesh, {used_bbox} bbox, {skipped} skipped | "
                f"{occ} occupied cells")

    @staticmethod
    def _footprint_rect(corners_world):
        pts = corners_world[:, :2]
        c = pts.mean(axis=0)
        ang = np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0])
        order = np.argsort(ang)
        ordered = pts[order]
        out = [ordered[0]]
        for p in ordered[1:]:
            if np.linalg.norm(p - out[-1]) > 1e-6:
                out.append(p)
        return np.array(out[:8])
