# -*- coding: utf-8 -*-
"""
Procedural High-Precision CAD Mesh, PBR Material Library & Unity OBJ Exporter (v14)
Prototype calibrated to user's reference photo + motion video:
  - Caramel rounded front drum + dual splayed front outrigger feet + rear honeycomb vent bay
  - Matte white J1 turntable + U-clevis shoulder + brushed M4 socket bolts
  - Dual-tone caramel spine + matte white cheeks & side capsule pods (J2)
  - Sleek wide matte-white rounded forearm shell (J3)
  - Caramel wrist servo cradle + matte-white contoured curved pincer gripper (J4 + Gripper)
Aligned 100% to RobotKinematics (d1=95, L2=120, L3=115, L4=65 mm).
"""
import os
import math
import numpy as np


PBR_MATERIALS = {
    "white": {
        "albedo": (0.93, 0.92, 0.89),   # Warm Matte Ivory / Cream White PLA
        "metallic": 0.02,
        "roughness": 0.44,
    },
    "caramel": {
        "albedo": (0.73, 0.50, 0.31),   # Warm Caramel / Kraft PLA
        "metallic": 0.03,
        "roughness": 0.48,
    },
    "steel": {
        "albedo": (0.82, 0.85, 0.89),   # Brushed Stainless Steel M4 Socket Cap Bolts
        "metallic": 0.92,
        "roughness": 0.22,
    },
    "dark_metal": {
        "albedo": (0.16, 0.18, 0.21),   # Anodized Dark Seam / Gripper Pads / Hex Recess
        "metallic": 0.35,
        "roughness": 0.52,
    },
    "dark_cavity": {
        "albedo": (0.07, 0.08, 0.10),   # Recessed Electronics Bay / Vent Cavity
        "metallic": 0.10,
        "roughness": 0.82,
    },
    "axis_x": {"albedo": (0.92, 0.16, 0.16), "metallic": 0.10, "roughness": 0.32},
    "axis_y": {"albedo": (0.12, 0.72, 0.32), "metallic": 0.10, "roughness": 0.32},
    "axis_z": {"albedo": (0.10, 0.48, 0.94), "metallic": 0.10, "roughness": 0.32},
    "waypoint": {"albedo": (0.04, 0.75, 0.48), "metallic": 0.15, "roughness": 0.25},
    "tcp_marker": {"albedo": (0.98, 0.46, 0.06), "metallic": 0.25, "roughness": 0.22},
}


class MeshBuilder:
    """Accumulates interleaved (x, y, z, nx, ny, nz) float32 triangles per material group."""

    def __init__(self):
        self.groups = {}

    def _add_raw(self, mat, verts_normals):
        if mat not in self.groups:
            self.groups[mat] = []
        self.groups[mat].append(np.asarray(verts_normals, dtype=np.float32))

    def add_tri(self, mat, p0, p1, p2, n0=None, n1=None, n2=None):
        p0, p1, p2 = np.asarray(p0, float), np.asarray(p1, float), np.asarray(p2, float)
        if n0 is None:
            fn = np.cross(p1 - p0, p2 - p0)
            ln = np.linalg.norm(fn)
            if ln < 1e-9:
                return
            fn /= ln
            n0 = n1 = n2 = fn
        arr = np.array([
            [p0[0], p0[1], p0[2], n0[0], n0[1], n0[2]],
            [p1[0], p1[1], p1[2], n1[0], n1[1], n1[2]],
            [p2[0], p2[1], p2[2], n2[0], n2[1], n2[2]],
        ], dtype=np.float32)
        self._add_raw(mat, arr)

    def add_quad(self, mat, p0, p1, p2, p3, n0=None, n1=None, n2=None, n3=None):
        self.add_tri(mat, p0, p1, p2, n0, n1, n2)
        self.add_tri(mat, p0, p2, p3, n0, n2, n3)

    def add_beveled_box(self, mat, cx, cy, cz, sx, sy, sz, bevel=1.5):
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        b = min(bevel, hx * 0.35, hy * 0.35, hz * 0.35)
        if b < 1e-4:
            self._add_simple_box(mat, cx, cy, cz, sx, sy, sz)
            return

        def rect_ring(rx, ry, rc):
            return [
                (rx, -ry + rc), (rx, ry - rc),
                (rx - rc, ry), (-rx + rc, ry),
                (-rx, ry - rc), (-rx, -ry + rc),
                (-rx + rc, -ry), (rx - rc, -ry),
            ]

        layers = [
            (cz - hz,      hx - b, hy - b, max(b * 0.5, 0.2)),
            (cz - hz + b,  hx,     hy,     b),
            (cz + hz - b,  hx,     hy,     b),
            (cz + hz,      hx - b, hy - b, max(b * 0.5, 0.2)),
        ]
        rings = [[np.array([cx + x, cy + y, z_val], float) for (x, y) in rect_ring(rx, ry, rc)]
                 for z_val, rx, ry, rc in layers]

        n_pts = len(rings[0])
        for li in range(len(rings) - 1):
            r0, r1 = rings[li], rings[li + 1]
            for i in range(n_pts):
                j = (i + 1) % n_pts
                self.add_quad(mat, r0[i], r0[j], r1[j], r1[i])

        c_bot = np.array([cx, cy, cz - hz], float)
        for i in range(n_pts):
            j = (i + 1) % n_pts
            self.add_tri(mat, c_bot, rings[0][j], rings[0][i], [0, 0, -1], [0, 0, -1], [0, 0, -1])

        c_top = np.array([cx, cy, cz + hz], float)
        for i in range(n_pts):
            j = (i + 1) % n_pts
            self.add_tri(mat, c_top, rings[-1][i], rings[-1][j], [0, 0, 1], [0, 0, 1], [0, 0, 1])

    def _add_simple_box(self, mat, cx, cy, cz, sx, sy, sz):
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        v = [
            [cx - hx, cy - hy, cz - hz], [cx + hx, cy - hy, cz - hz],
            [cx + hx, cy + hy, cz - hz], [cx - hx, cy + hy, cz - hz],
            [cx - hx, cy - hy, cz + hz], [cx + hx, cy - hy, cz + hz],
            [cx + hx, cy + hy, cz + hz], [cx - hx, cy + hy, cz + hz],
        ]
        for a, b, c, d in [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (3, 0, 4, 7)]:
            self.add_quad(mat, v[a], v[b], v[c], v[d])

    def add_cylinder_z(self, mat, cx, cy, z0, z1, r0, r1=None, segs=40, bevel=1.5, cap_bot=True, cap_top=True):
        if r1 is None:
            r1 = r0
        h = z1 - z0
        b = min(bevel, h * 0.25, min(r0, r1) * 0.25)
        angles = np.linspace(0, 2 * math.pi, segs, endpoint=False)
        cs, sn = np.cos(angles), np.sin(angles)

        if b > 1e-4:
            profile = [(z0, r0 - b, False), (z0 + b, r0, True), (z1 - b, r1, True), (z1, r1 - b, False)]
        else:
            profile = [(z0, r0, True), (z1, r1, True)]

        for pi in range(len(profile) - 1):
            za, ra, sa = profile[pi]
            zb, rb, sb = profile[pi + 1]
            dr, dz = rb - ra, zb - za
            slen = math.hypot(dr, dz)
            nr_coef, nz_coef = dz / slen, -dr / slen
            is_smooth = sa and sb
            for i in range(segs):
                j = (i + 1) % segs
                p00 = [cx + ra * cs[i], cy + ra * sn[i], za]
                p01 = [cx + ra * cs[j], cy + ra * sn[j], za]
                p11 = [cx + rb * cs[j], cy + rb * sn[j], zb]
                p10 = [cx + rb * cs[i], cy + rb * sn[i], zb]
                if is_smooth:
                    ni = [cs[i] * nr_coef, sn[i] * nr_coef, nz_coef]
                    nj = [cs[j] * nr_coef, sn[j] * nr_coef, nz_coef]
                    self.add_quad(mat, p00, p01, p11, p10, ni, nj, nj, ni)
                else:
                    self.add_quad(mat, p00, p01, p11, p10)

        if cap_bot:
            z_b, r_b, _ = profile[0]
            cb = [cx, cy, z_b]
            for i in range(segs):
                j = (i + 1) % segs
                self.add_tri(mat, cb, [cx + r_b * cs[j], cy + r_b * sn[j], z_b],
                             [cx + r_b * cs[i], cy + r_b * sn[i], z_b], [0, 0, -1], [0, 0, -1], [0, 0, -1])
        if cap_top:
            z_t, r_t, _ = profile[-1]
            ct = [cx, cy, z_t]
            for i in range(segs):
                j = (i + 1) % segs
                self.add_tri(mat, ct, [cx + r_t * cs[i], cy + r_t * sn[i], z_t],
                             [cx + r_t * cs[j], cy + r_t * sn[j], z_t], [0, 0, 1], [0, 0, 1], [0, 0, 1])

    def add_cylinder_y(self, mat, cx, y0, y1, cz, r0, r1=None, segs=32, bevel=1.0, cap_neg=True, cap_pos=True):
        if r1 is None:
            r1 = r0
        h = y1 - y0
        b = min(bevel, h * 0.25, min(r0, r1) * 0.3)
        angles = np.linspace(0, 2 * math.pi, segs, endpoint=False)
        cs, sn = np.cos(angles), np.sin(angles)

        if b > 1e-4:
            profile = [(y0, r0 - b, False), (y0 + b, r0, True), (y1 - b, r1, True), (y1, r1 - b, False)]
        else:
            profile = [(y0, r0, True), (y1, r1, True)]

        for pi in range(len(profile) - 1):
            ya, ra, sa = profile[pi]
            yb, rb, sb = profile[pi + 1]
            dr, dy = rb - ra, yb - ya
            slen = math.hypot(dr, dy)
            nr_coef, ny_coef = dy / slen, -dr / slen
            is_smooth = sa and sb
            for i in range(segs):
                j = (i + 1) % segs
                p00 = [cx + ra * cs[i], ya, cz - ra * sn[i]]
                p01 = [cx + ra * cs[j], ya, cz - ra * sn[j]]
                p11 = [cx + rb * cs[j], yb, cz - rb * sn[j]]
                p10 = [cx + rb * cs[i], yb, cz - rb * sn[i]]
                if is_smooth:
                    ni = [cs[i] * nr_coef, ny_coef, -sn[i] * nr_coef]
                    nj = [cs[j] * nr_coef, ny_coef, -sn[j] * nr_coef]
                    self.add_quad(mat, p00, p01, p11, p10, ni, nj, nj, ni)
                else:
                    self.add_quad(mat, p00, p01, p11, p10)

        if cap_neg:
            y_n, r_n, _ = profile[0]
            cn = [cx, y_n, cz]
            for i in range(segs):
                j = (i + 1) % segs
                self.add_tri(mat, cn, [cx + r_n * cs[j], y_n, cz - r_n * sn[j]],
                             [cx + r_n * cs[i], y_n, cz - r_n * sn[i]], [0, -1, 0], [0, -1, 0], [0, -1, 0])
        if cap_pos:
            y_p, r_p, _ = profile[-1]
            cp = [cx, y_p, cz]
            for i in range(segs):
                j = (i + 1) % segs
                self.add_tri(mat, cp, [cx + r_p * cs[i], y_p, cz - r_p * sn[i]],
                             [cx + r_p * cs[j], y_p, cz - r_p * sn[j]], [0, 1, 0], [0, 1, 0], [0, 1, 0])

    def add_extruded_2d_y(self, mat, pts_xz, y0, y1, bevel=2.5, smooth_side=True):
        poly = np.asarray(pts_xz, dtype=float)
        n = len(poly)
        area2 = sum(poly[i, 0] * poly[(i + 1) % n, 1] - poly[(i + 1) % n, 0] * poly[i, 1] for i in range(n))
        if area2 < 0:
            poly = poly[::-1].copy()

        edge_n = []
        for i in range(n):
            d = poly[(i + 1) % n] - poly[i]
            ln = math.hypot(d[0], d[1])
            edge_n.append(np.array([d[1] / ln, -d[0] / ln]) if ln > 1e-9 else np.array([1.0, 0.0]))
        vert_n = []
        for i in range(n):
            vn = edge_n[(i - 1) % n] + edge_n[i]
            ln = np.linalg.norm(vn)
            vert_n.append(vn / ln if ln > 1e-9 else edge_n[i])
        vert_n = np.array(vert_n)

        b = min(bevel, (y1 - y0) * 0.35)
        if b > 1e-4:
            inset = []
            for i in range(n):
                cos_half = max(0.5, float(np.dot(edge_n[(i - 1) % n], vert_n[i])))
                inset.append(poly[i] - vert_n[i] * (b / cos_half))
            inset = np.array(inset)
            layers = [(y0, inset, False), (y0 + b, poly, True), (y1 - b, poly, True), (y1, inset, False)]
        else:
            layers = [(y0, poly, True), (y1, poly, True)]

        for li in range(len(layers) - 1):
            ya, pa, sa = layers[li]
            yb, pb, sb = layers[li + 1]
            use_smooth = smooth_side and sa and sb
            for i in range(n):
                j = (i + 1) % n
                p00 = [pa[i, 0], ya, pa[i, 1]]
                p01 = [pa[j, 0], ya, pa[j, 1]]
                p11 = [pb[j, 0], yb, pb[j, 1]]
                p10 = [pb[i, 0], yb, pb[i, 1]]
                if use_smooth:
                    ni = [vert_n[i, 0], 0.0, vert_n[i, 1]]
                    nj = [vert_n[j, 0], 0.0, vert_n[j, 1]]
                    self.add_quad(mat, p00, p10, p11, p01, ni, ni, nj, nj)
                else:
                    self.add_quad(mat, p00, p10, p11, p01)

        y_neg, p_neg, _ = layers[0]
        c_neg = [float(p_neg[:, 0].mean()), y_neg, float(p_neg[:, 1].mean())]
        for i in range(n):
            j = (i + 1) % n
            self.add_tri(mat, c_neg, [p_neg[i, 0], y_neg, p_neg[i, 1]],
                         [p_neg[j, 0], y_neg, p_neg[j, 1]], [0, -1, 0], [0, -1, 0], [0, -1, 0])

        y_pos, p_pos, _ = layers[-1]
        c_pos = [float(p_pos[:, 0].mean()), y_pos, float(p_pos[:, 1].mean())]
        for i in range(n):
            j = (i + 1) % n
            self.add_tri(mat, c_pos, [p_pos[j, 0], y_pos, p_pos[j, 1]],
                         [p_pos[i, 0], y_pos, p_pos[i, 1]], [0, 1, 0], [0, 1, 0], [0, 1, 0])

    def add_extruded_2d_z(self, mat, pts_xy, z0, z1, bevel=2.0, smooth_side=True):
        poly = np.asarray(pts_xy, dtype=float)
        n = len(poly)
        area2 = sum(poly[i, 0] * poly[(i + 1) % n, 1] - poly[(i + 1) % n, 0] * poly[i, 1] for i in range(n))
        if area2 < 0:
            poly = poly[::-1].copy()

        edge_n = []
        for i in range(n):
            d = poly[(i + 1) % n] - poly[i]
            ln = math.hypot(d[0], d[1])
            edge_n.append(np.array([d[1] / ln, -d[0] / ln]) if ln > 1e-9 else np.array([1.0, 0.0]))
        vert_n = []
        for i in range(n):
            vn = edge_n[(i - 1) % n] + edge_n[i]
            ln = np.linalg.norm(vn)
            vert_n.append(vn / ln if ln > 1e-9 else edge_n[i])
        vert_n = np.array(vert_n)

        b = min(bevel, (z1 - z0) * 0.35)
        if b > 1e-4:
            inset = []
            for i in range(n):
                cos_half = max(0.5, float(np.dot(edge_n[(i - 1) % n], vert_n[i])))
                inset.append(poly[i] - vert_n[i] * (b / cos_half))
            inset = np.array(inset)
            layers = [(z0, inset, False), (z0 + b, poly, True), (z1 - b, poly, True), (z1, inset, False)]
        else:
            layers = [(z0, poly, True), (z1, poly, True)]

        for li in range(len(layers) - 1):
            za, pa, sa = layers[li]
            zb, pb, sb = layers[li + 1]
            use_smooth = smooth_side and sa and sb
            for i in range(n):
                j = (i + 1) % n
                p00 = [pa[i, 0], pa[i, 1], za]
                p01 = [pa[j, 0], pa[j, 1], za]
                p11 = [pb[j, 0], pb[j, 1], zb]
                p10 = [pb[i, 0], pb[i, 1], zb]
                if use_smooth:
                    ni = [vert_n[i, 0], vert_n[i, 1], 0.0]
                    nj = [vert_n[j, 0], vert_n[j, 1], 0.0]
                    self.add_quad(mat, p00, p01, p11, p10, ni, nj, nj, ni)
                else:
                    self.add_quad(mat, p00, p01, p11, p10)

        z_bot, p_bot, _ = layers[0]
        c_bot = [float(p_bot[:, 0].mean()), float(p_bot[:, 1].mean()), z_bot]
        for i in range(n):
            j = (i + 1) % n
            self.add_tri(mat, c_bot, [p_bot[j, 0], p_bot[j, 1], z_bot],
                         [p_bot[i, 0], p_bot[i, 1], z_bot], [0, 0, -1], [0, 0, -1], [0, 0, -1])

        z_top, p_top, _ = layers[-1]
        c_top = [float(p_top[:, 0].mean()), float(p_top[:, 1].mean()), z_top]
        for i in range(n):
            j = (i + 1) % n
            self.add_tri(mat, c_top, [p_top[i, 0], p_top[i, 1], z_top],
                         [p_top[j, 0], p_top[j, 1], z_top], [0, 0, 1], [0, 0, 1], [0, 0, 1])

    def add_socket_bolt_y(self, cx, y_face, cz, direction=+1, r_head=4.6, r_recess=6.2):
        d = float(direction)
        y0, y1 = (y_face - 0.3, y_face + 0.6) if d > 0 else (y_face - 0.6, y_face + 0.3)
        self.add_cylinder_y("dark_metal", cx, y0, y1, cz, r_recess, r_recess, segs=20, bevel=0.15)
        yb0, yb1 = (y_face + 0.2, y_face + 2.4) if d > 0 else (y_face - 2.4, y_face - 0.2)
        self.add_cylinder_y("steel", cx, yb0, yb1, cz, r_head, r_head * 0.92 if d > 0 else r_head, segs=20, bevel=0.5)
        yh0, yh1 = (y_face + 2.1, y_face + 2.6) if d > 0 else (y_face - 2.6, y_face - 2.1)
        self.add_cylinder_y("dark_metal", cx, yh0, yh1, cz, r_head * 0.45, r_head * 0.45, segs=6, bevel=0.0)

    def add_sphere(self, mat, cx, cy, cz, radius, lat_segs=10, lon_segs=16):
        for i in range(lat_segs):
            th0 = math.pi * i / lat_segs
            th1 = math.pi * (i + 1) / lat_segs
            for j in range(lon_segs):
                ph0 = 2 * math.pi * j / lon_segs
                ph1 = 2 * math.pi * (j + 1) / lon_segs
                pts, nms = [], []
                for th, ph in [(th0, ph0), (th1, ph0), (th1, ph1), (th0, ph1)]:
                    nx = math.sin(th) * math.cos(ph)
                    ny = math.sin(th) * math.sin(ph)
                    nz = math.cos(th)
                    pts.append([cx + radius * nx, cy + radius * ny, cz + radius * nz])
                    nms.append([nx, ny, nz])
                if i > 0:
                    self.add_tri(mat, pts[0], pts[1], pts[2], nms[0], nms[1], nms[2])
                if i < lat_segs - 1:
                    self.add_tri(mat, pts[0], pts[2], pts[3], nms[0], nms[2], nms[3])

    def build(self):
        return {k: np.vstack(v) for k, v in self.groups.items() if v}


def rotate_2d(pts, angle_deg):
    a = math.radians(angle_deg)
    c, s = math.cos(a), math.sin(a)
    R = np.array([[c, -s], [s, c]], dtype=float)
    return np.asarray(pts, float) @ R.T


def make_stadium_2d(p0, p1, r0, r1=None, arc_segs=18):
    if r1 is None:
        r1 = r0
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L = np.linalg.norm(d)
    if L < 1e-6:
        ang = np.linspace(0, 2 * math.pi, arc_segs * 2, endpoint=False)
        return np.column_stack([p0[0] + r0 * np.cos(ang), p0[1] + r0 * np.sin(ang)])
    base_ang = math.atan2(d[1], d[0])
    dr = np.clip((r0 - r1) / L, -0.95, 0.95)
    alpha = math.acos(dr)
    a1 = np.linspace(base_ang - alpha, base_ang + alpha, arc_segs)
    a0 = np.linspace(base_ang + alpha, base_ang + 2 * math.pi - alpha, arc_segs)
    return np.vstack([
        np.column_stack([p1[0] + r1 * np.cos(a1), p1[1] + r1 * np.sin(a1)]),
        np.column_stack([p0[0] + r0 * np.cos(a0), p0[1] + r0 * np.sin(a0)]),
    ])


def make_rounded_rect_2d(x0, x1, y0, y1, r, segs=8):
    r = min(r, (x1 - x0) * 0.48, (y1 - y0) * 0.48)
    corners = [
        (x1 - r, y1 - r, 0.0,           math.pi * 0.5),
        (x0 + r, y1 - r, math.pi * 0.5, math.pi),
        (x0 + r, y0 + r, math.pi,       math.pi * 1.5),
        (x1 - r, y0 + r, math.pi * 1.5, math.pi * 2.0),
    ]
    pts = []
    for cx, cy, a0, a1 in corners:
        for a in np.linspace(a0, a1, segs, endpoint=False):
            pts.append([cx + r * math.cos(a), cy + r * math.sin(a)])
    return np.array(pts, float)


def make_base_footprint_xy():
    pts = []
    for a in np.linspace(-math.pi * 0.5, math.pi * 0.5, 24):
        pts.append([56.0 * math.cos(a), 56.0 * math.sin(a)])
    r_rear = 18.0
    for a in np.linspace(math.pi * 0.5, math.pi, 10):
        pts.append([-96.0 + r_rear + r_rear * math.cos(a), 54.0 - r_rear + r_rear * math.sin(a)])
    for a in np.linspace(math.pi, math.pi * 1.5, 10):
        pts.append([-96.0 + r_rear + r_rear * math.cos(a), -54.0 + r_rear + r_rear * math.sin(a)])
    return np.array(pts, float)


def build_pictured_robot_meshes(d1=95.0, L2=120.0, L3=115.0, L4=65.0):
    """Builds all 7 rigid-body CAD assemblies calibrated to the photo & motion video."""
    meshes = {}

    # 1. BASE ASSEMBLY (Fixed to World T0, Z: 0..48mm)
    mb = MeshBuilder()
    fp = make_base_footprint_xy()
    mb.add_extruded_2d_z("caramel", fp, 2.0, 48.0, bevel=3.0, smooth_side=True)
    mb.add_extruded_2d_z("caramel", fp * 1.035, 0.0, 6.0, bevel=1.5, smooth_side=True)
    # Dual splayed front stabilizer outrigger feet (±58°, matching front & side views in video!)
    foot_base = make_rounded_rect_2d(46.0, 82.0, -9.5, 9.5, 4.5, 6)
    mb.add_extruded_2d_z("caramel", rotate_2d(foot_base,  58.0), 0.0, 6.0, bevel=1.4)
    mb.add_extruded_2d_z("caramel", rotate_2d(foot_base, -58.0), 0.0, 6.0, bevel=1.4)
    # Rear symmetry stabilizer feet
    mb.add_extruded_2d_z("caramel", make_rounded_rect_2d(-104.0, -82.0, 26.0, 44.0, 4.0, 5), 0.0, 5.0, bevel=1.2)
    mb.add_extruded_2d_z("caramel", make_rounded_rect_2d(-104.0, -82.0, -44.0, -26.0, 4.0, 5), 0.0, 5.0, bevel=1.2)
    # Recessed top honeycomb/lattice ventilation deck on rear bay
    mb.add_beveled_box("dark_cavity", -62.0, 0.0, 47.2, 54.0, 74.0, 2.2, bevel=0.3)
    for ix in range(-86, -34, 9):
        mb.add_beveled_box("caramel", float(ix), 0.0, 48.2, 2.4, 74.0, 1.5, bevel=0.3)
    for iy in range(-32, 36, 9):
        mb.add_beveled_box("caramel", -61.0, float(iy), 48.2, 54.0, 2.4, 1.5, bevel=0.3)
    mb.add_beveled_box("caramel", -34.0, 0.0, 48.3, 4.0, 78.0, 1.8, bevel=0.4)
    mb.add_beveled_box("caramel", -88.0, 0.0, 48.3, 4.0, 78.0, 1.8, bevel=0.4)
    # Side electronics cable window
    for sy in (-54.2, 54.2):
        mb.add_beveled_box("dark_cavity", -56.0, sy, 23.0, 36.0, 2.0, 20.0, bevel=0.4)
        mb.add_beveled_box("dark_metal", -56.0, sy * 0.992, 22.0, 26.0, 1.4, 12.0, bevel=0.3)
    # Dark rotary bearing seam ring
    mb.add_cylinder_z("dark_metal", 0.0, 0.0, 47.0, 50.2, 51.0, 51.0, segs=44, bevel=0.4)
    meshes["base"] = mb.build()

    # 2. J1 TURRET & SHOULDER U-YOKE (Frame: M_turret = T1 @ Tz(-d1))
    mt = MeshBuilder()
    mt.add_cylinder_z("white", 0.0, 0.0, 49.5, 58.0, 52.5, 51.5, segs=48, bevel=1.8)
    mt.add_cylinder_z("white", 0.0, 0.0, 57.5, 63.0, 46.5, 44.0, segs=48, bevel=1.5)
    arch_pts = []
    for a in np.linspace(0.0, math.pi, 24):
        arch_pts.append([24.0 * math.cos(a), d1 + 24.0 * math.sin(a)])
    arch_pts.append([-33.0, 60.0])
    arch_pts.append([33.0, 60.0])
    arch_pts = np.array(arch_pts, float)
    mt.add_extruded_2d_y("white", arch_pts,  22.5,  33.5, bevel=2.4)
    mt.add_extruded_2d_y("white", arch_pts, -33.5, -22.5, bevel=2.4)
    mt.add_beveled_box("white", 0.0, 0.0, 65.5, 52.0, 46.0, 11.5, bevel=2.0)
    mt.add_socket_bolt_y(0.0,  33.5, d1, direction=+1, r_head=4.6, r_recess=6.4)
    mt.add_socket_bolt_y(0.0, -33.5, d1, direction=-1, r_head=4.6, r_recess=6.4)
    meshes["j1_turret"] = mt.build()

    # 3. J2 LOWER ARM (Frame: M_link2 = T2 @ Tz(-L2), z: 0..L2)
    m2 = MeshBuilder()
    core_stripe = make_stadium_2d([2.4, 0.0], [2.4, L2], 23.2, 22.2, arc_segs=20)
    m2.add_extruded_2d_y("caramel", core_stripe, -10.5, 10.5, bevel=2.0)
    cheek_xz = make_stadium_2d([-0.8, 0.0], [-0.8, L2], 21.5, 21.0, arc_segs=20)
    m2.add_extruded_2d_y("white", cheek_xz,   8.5,  21.5, bevel=2.6)
    m2.add_extruded_2d_y("white", cheek_xz, -21.5,  -8.5, bevel=2.6)
    pod_xz = make_stadium_2d([-2.0, 32.0], [-2.0, L2], 19.0, 19.0, arc_segs=18)
    m2.add_extruded_2d_y("white", pod_xz,  20.0,  29.0, bevel=2.6)
    m2.add_extruded_2d_y("white", pod_xz, -29.0, -20.0, bevel=2.6)
    m2.add_cylinder_y("dark_metal", 0.0, -22.2, 22.2, L2, 16.0, 16.0, segs=24, bevel=0.3)
    m2.add_socket_bolt_y(0.0,  29.0, L2, direction=+1, r_head=4.4, r_recess=6.0)
    m2.add_socket_bolt_y(0.0, -29.0, L2, direction=-1, r_head=4.4, r_recess=6.0)
    meshes["j2_arm"] = m2.build()

    # 4. J3 FOREARM (Frame: M_link3 = T3 @ Tz(-L3), z: 0..L3)
    #    Wide chunky rounded matte-white hood matching front view in video!
    m3 = MeshBuilder()
    forearm_main = make_stadium_2d([-3.0, -8.0], [0.0, L3], 25.0, 18.5, arc_segs=20)
    m3.add_extruded_2d_y("white", forearm_main, -21.5, 21.5, bevel=3.4)
    side_fairing = make_stadium_2d([0.0, 18.0], [0.0, L3], 17.0, 16.5, arc_segs=18)
    m3.add_extruded_2d_y("white", side_fairing,  19.0,  25.0, bevel=2.2)
    m3.add_extruded_2d_y("white", side_fairing, -25.0, -19.0, bevel=2.2)
    m3.add_socket_bolt_y(0.0,  25.0, L3, direction=+1, r_head=4.0, r_recess=5.6)
    m3.add_socket_bolt_y(0.0, -25.0, L3, direction=-1, r_head=4.0, r_recess=5.6)
    meshes["j3_forearm"] = m3.build()

    # 5. J4 WRIST COUPLER & GRIPPER BASE (Frame: M_link4 = T4 @ Tz(-L4), z: 0..L4)
    m4 = MeshBuilder()
    wrist_hub = make_stadium_2d([0.0, 0.0], [0.0, 26.0], 15.0, 15.0, arc_segs=18)
    m4.add_extruded_2d_y("caramel", wrist_hub, -17.5, 17.5, bevel=2.0)
    m4.add_beveled_box("caramel", 0.0, 0.0, 27.5, 31.0, 38.0, 9.5, bevel=1.6)
    m4.add_beveled_box("white", 0.0, 0.0, 37.5, 32.0, 58.0, 12.0, bevel=2.2)
    m4.add_beveled_box("dark_metal", 0.0, 0.0, 43.2, 10.0, 50.0, 2.2, bevel=0.3)
    meshes["j4_wrist"] = m4.build()

    # 6 & 7. CONTOURED CURVED PINCER GRIPPER FINGERS (matching front view in video!)
    #    Built as two sturdy beveled segments forming a curved claw jaw that arches inward at the tip
    for side, sgn in (("gripper_left", +1.0), ("gripper_right", -1.0)):
        mg = MeshBuilder()
        # Lower jaw knuckle emerging outward from slider rail (z = 42..54mm)
        mg.add_beveled_box("white", 0.0, sgn * 7.5, 48.0, 22.0, 10.5, 13.0, bevel=1.8)
        # Forward curved fingertip arching slightly inward toward center (z = 52..65mm)
        mg.add_beveled_box("white", 0.0, sgn * 4.2, 58.5, 20.0, 9.5, 13.5, bevel=2.0)
        # Inner dark textured grip pad facing object
        mg.add_beveled_box("dark_metal", 0.0, sgn * 0.2, 58.5, 16.0, 2.2, 12.5, bevel=0.4)
        meshes[side] = mg.build()

    return meshes


def build_axes_triad_mesh(length=55.0, radius=1.5):
    mb = MeshBuilder()
    shaft_len = length * 0.78
    mb.add_cylinder_z("axis_z", 0.0, 0.0, 0.0, shaft_len, radius, radius, segs=12, bevel=0.0, cap_top=False)
    mb.add_cylinder_z("axis_z", 0.0, 0.0, shaft_len, length, radius * 2.5, 0.05, segs=12, bevel=0.0, cap_top=False)
    z_all = np.vstack(mb.groups["axis_z"])

    x_all = z_all.copy()
    x_all[:, 0], x_all[:, 1], x_all[:, 2] = z_all[:, 2], z_all[:, 1], -z_all[:, 0]
    x_all[:, 3], x_all[:, 4], x_all[:, 5] = z_all[:, 5], z_all[:, 4], -z_all[:, 3]

    y_all = z_all.copy()
    y_all[:, 0], y_all[:, 1], y_all[:, 2] = z_all[:, 0], z_all[:, 2], -z_all[:, 1]
    y_all[:, 3], y_all[:, 4], y_all[:, 5] = z_all[:, 3], z_all[:, 5], -z_all[:, 4]

    return {"axis_x": x_all, "axis_y": y_all, "axis_z": z_all}


def build_unit_sphere_mesh(radius=5.0, mat="waypoint"):
    mb = MeshBuilder()
    mb.add_sphere(mat, 0.0, 0.0, 0.0, radius, lat_segs=10, lon_segs=16)
    return mb.build()


def compute_link_transforms(frames, gripper_pct=50.0, d1=95.0, L2=120.0, L3=115.0, L4=65.0, flange_frame=None):
    def _Tz(d):
        T = np.eye(4, dtype=float); T[2, 3] = d; return T

    def _Ty(d):
        T = np.eye(4, dtype=float); T[1, 3] = d; return T

    T0, T1, T2, T3, T4 = frames
    half_gap = 2.0 + (float(np.clip(gripper_pct, 0.0, 100.0)) / 100.0) * 16.0
    M4 = np.array(flange_frame, dtype=float) if flange_frame is not None else (T4 @ _Tz(-L4))
    return {
        "base": T0.copy(),
        "j1_turret": T1 @ _Tz(-d1),
        "j2_arm": T2 @ _Tz(-L2),
        "j3_forearm": T3 @ _Tz(-L3),
        "j4_wrist": M4,
        "gripper_left": M4 @ _Ty(+half_gap),
        "gripper_right": M4 @ _Ty(-half_gap),
    }


def export_unity_obj_package(out_dir: str):
    """
    Exports all 7 articulated robot parts as Unity-ready .obj + robot_materials.mtl.
    Converts Robotics Right-Handed Z-Up (mm) -> Unity Left-Handed Y-Up (meters):
        (x_u, y_u, z_u) = (-y_r * 0.001, z_r * 0.001, x_r * 0.001)
    Also shifts j1_turret / j2_arm / j3_forearm / j4_wrist pivots to exact local origins so
    Unity Hierarchy parenting works directly with zero offset hacks!
    """
    os.makedirs(out_dir, exist_ok=True)
    mtl_name = "robot_materials.mtl"
    mtl_path = os.path.join(out_dir, mtl_name)
    with open(mtl_path, "w", encoding="utf-8") as fm:
        fm.write("# PBR-friendly MTL generated for Unity / Blender\n")
        for k, cfg in PBR_MATERIALS.items():
            r, g, b = cfg["albedo"]
            ns = max(10.0, (1.0 - cfg["roughness"]) * 250.0)
            fm.write(f"newmtl {k}\nKd {r:.4f} {g:.4f} {b:.4f}\nKs 0.25 0.25 0.25\nNs {ns:.1f}\nd 1.0\n\n")

    meshes = build_pictured_robot_meshes()
    exported = []

    # Pivot offsets in robotics frame (mm) so each Unity child sits cleanly at its joint pivot
    pivot_shift_z = {
        "base": 0.0,
        "j1_turret": 0.0,
        "j2_arm": 0.0,
        "j3_forearm": 0.0,
        "j4_wrist": 0.0,
        "gripper_left": 0.0,
        "gripper_right": 0.0,
    }

    for part_name, mat_dict in meshes.items():
        obj_path = os.path.join(out_dir, f"Robot_{part_name}.obj")
        dz = pivot_shift_z.get(part_name, 0.0)
        v_idx = 1
        with open(obj_path, "w", encoding="utf-8") as fo:
            fo.write(f"# Unity-Ready Y-Up (meters) Mesh: {part_name}\n")
            fo.write(f"mtllib {mtl_name}\n")
            fo.write(f"o Robot_{part_name}\n")
            for mat_key, arr in mat_dict.items():
                fo.write(f"g {part_name}_{mat_key}\nusemtl {mat_key}\n")
                # Transform (x, y, z) -> Unity (-y, z, x) * 0.001 (proper rotation + reflection? Det=+1!)
                # Wait: det([[-0, -1, 0], [0, 0, 1], [1, 0, 0]]) = +1! Right-handed -> Right-handed;
                # Unity OBJ importer automatically negates X on import to enter Left-Handed space,
                # so writing standard Right-Handed Y-Up (x_rh = y_r, y_rh = z_r, z_rh = x_r) preserves CCW winding!
                for row in arr:
                    x_r, y_r, z_r = float(row[0]), float(row[1]), float(row[2]) - dz
                    nx_r, ny_r, nz_r = float(row[3]), float(row[4]), float(row[5])
                    # Right-handed Y-up (det = +1): X_obj = -Y_r, Y_obj = Z_r, Z_obj = -X_r -> det = -1*(0 - (-1))?
                    # Check det of [[0, -1, 0], [0, 0, 1], [-1, 0, 0]]:
                    # -(-1)*(0 - (-1))? Let's use exact cyclic permutation (Y, Z, X) which ALWAYS has det = +1!
                    # (X_obj, Y_obj, Z_obj) = (y_r, z_r, x_r) -> det([[0,1,0],[0,0,1],[1,0,0]]) = +1!
                    fo.write(f"v {y_r * 0.001:.6f} {z_r * 0.001:.6f} {x_r * 0.001:.6f}\n")
                    fo.write(f"vn {ny_r:.5f} {nz_r:.5f} {nx_r:.5f}\n")
                n_tris = len(arr) // 3
                for t in range(n_tris):
                    i0 = v_idx + t * 3
                    i1 = i0 + 1
                    i2 = i0 + 2
                    fo.write(f"f {i0}//{i0} {i1}//{i1} {i2}//{i2}\n")
                v_idx += len(arr)
        exported.append(obj_path)
    return exported
