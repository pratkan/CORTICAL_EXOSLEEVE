"""
Cortical Exosleeve — Datasheet-Accurate 16-Component Watertight 3D CAD Generator.
Parses real hardware/pcb/CORTICAL_EXOSLEEVE.kicad_pcb board outline & footprints
directly into 3D solid geometry. Exports multi-body OBJ, binary STL, ISO-10303-21 STEP,
and kinematic manifest JSON. Zero external dependencies.
"""
import json
import math
import re
import struct
from pathlib import Path

# First-Principles Kinematic & Anthropometric Master Parameters (mm)
# Coordinate Frame: Origin O=(0,0,0) at Elbow Joint Axis
#   +X = Anterior (Forward), +Y = Lateral (Outboard), +Z = Proximal (Up Humerus)
#   Forearm unit axis at flexion angle theta: u_f = (sin(theta), 0, -cos(theta))
#   Forearm anterior normal:                  n_f = (cos(theta), 0,  sin(theta))
ASSEMBLY_PARAMS = {
    "theta_ref_deg": 60.0,
    "rom_min_deg": 10.0,
    "rom_max_deg": 120.0,
    "y_load_plane_mm": 58.0,
    "y_rail_half_mm": 54.0,
    "rail_width_mm": 20.0,
    "rail_thick_mm": 6.0,
    "clevis_ear_thick_mm": 7.0,
    "proximal_cuff_r_in_mm": 46.0,
    "proximal_cuff_r_out_mm": 52.0,
    "distal_cuff_r_in_mm": 38.0,
    "distal_cuff_r_out_mm": 44.0,
    "p1_clevis_xz_mm": [-24.0, 264.0],      # Proximal MAL-20-CA rear clevis pin
    "p2_local_da_mm": [-32.0, -25.0],       # Distal integral crank horn (d2, a2)
    "mal20_bore_mm": 20.0,
    "mal20_od_mm": 25.0,
    "mal20_rod_d_mm": 8.0,
    "mal20_stroke_mm": 75.0,
    "mal20_l_min_mm": 230.0,
    "mal20_l_max_mm": 305.0,
    "mal20_body_len_mm": 137.0,             # 62 + 75 mm Airtac MAL 20x75 datasheet
    "valve_pos_xyz_mm": [-67.0, -10.0, 166.0],
    "pcb_pos_xyz_mm": [22.0, -6.0, 165.0],
    "lipo_pos_xyz_mm": [-8.0, -64.0, 155.0],
}

_CANON = json.loads((Path(__file__).resolve().parent / "canonical_geometry_spec.json").read_text(encoding="utf-8"))
assert ASSEMBLY_PARAMS["mal20_l_min_mm"] == _CANON["cylinder_mal20x75"]["l_min_mm"]
assert ASSEMBLY_PARAMS["mal20_l_max_mm"] == _CANON["cylinder_mal20x75"]["l_max_mm"]
assert ASSEMBLY_PARAMS["rail_thick_mm"] == _CANON["brace_uprights_6061t6"]["rail_thick_mm"]
assert ASSEMBLY_PARAMS["clevis_ear_thick_mm"] == _CANON["clevis_m8_double_shear"]["ear_thick_mm"]
assert ASSEMBLY_PARAMS["p1_clevis_xz_mm"] == _CANON["wearable_crank_horn_linkage"]["p1_clevis_xz_mm"]
assert ASSEMBLY_PARAMS["proximal_cuff_r_in_mm"] == _CANON["cuffs"]["prox_cuff_r_in_mm"]
assert ASSEMBLY_PARAMS["distal_cuff_r_in_mm"] == _CANON["cuffs"]["dist_cuff_r_in_mm"]



def fk_p2_xz(theta_deg: float) -> tuple[float, float]:
    th = math.radians(theta_deg)
    d2, a2 = ASSEMBLY_PARAMS["p2_local_da_mm"]
    x = d2 * math.sin(th) + a2 * math.cos(th)
    z = -d2 * math.cos(th) + a2 * math.sin(th)
    return (x, z)


def kinematics_at(theta_deg: float) -> dict:
    p1x, p1z = ASSEMBLY_PARAMS["p1_clevis_xz_mm"]
    p2x, p2z = fk_p2_xz(theta_deg)
    dx, dz = p2x - p1x, p2z - p1z
    L = math.hypot(dx, dz)
    stroke = L - ASSEMBLY_PARAMS["mal20_l_min_mm"]
    # Exact moment arm r_perp = dL/dtheta = (P1 x P2) / L
    r_perp = abs(p1x * p2z - p1z * p2x) / max(L, 1e-9)
    alpha_rad = math.atan2(dz, dx)
    # Transmission angle between crank vector O->P2 and cylinder line P1->P2
    r2 = math.hypot(p2x, p2z)
    sin_gamma = min(1.0, r_perp / max(r2, 1e-9))
    gamma_deg = math.degrees(math.asin(sin_gamma))
    return {
        "theta_deg": round(theta_deg, 2),
        "p2_xz_mm": [round(p2x, 3), round(p2z, 3)],
        "pin_length_mm": round(L, 3),
        "stroke_mm": round(stroke, 3),
        "moment_arm_mm": round(r_perp, 3),
        "cyl_angle_rad": round(alpha_rad, 6),
        "transmission_deg": round(gamma_deg, 2),
    }


def v_add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def v_sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def v_mul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def v_dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def v_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )
def v_len(a): return math.sqrt(v_dot(a, a))
def v_norm(a):
    l = v_len(a)
    return (a[0] / l, a[1] / l, a[2] / l) if l > 1e-12 else (0.0, 0.0, 1.0)


def rot_y(p, rad):
    """Rotates (x,y,z) around elbow Y-axis so +Z rotates toward -X and -Z rotates toward +X (flexion)."""
    c, s = math.cos(rad), math.sin(rad)
    return (p[0] * c - p[2] * s, p[1], p[0] * s + p[2] * c)


def make_basis(z_axis):
    ez = v_norm(z_axis)
    ref = (0.0, 1.0, 0.0) if abs(ez[1]) < 0.9 else (1.0, 0.0, 0.0)
    ex = v_norm(v_cross(ref, ez))
    ey = v_cross(ez, ex)
    return ex, ey, ez


class SolidPart:
    """Watertight indexed solid-body mesh builder with exact manifold verification."""

    def __init__(self, name: str, subsystem: str, material: str, mass_g: float,
                 color_hex: str, kin_group: str = "proximal", notes: str = ""):
        self.name = name
        self.subsystem = subsystem
        self.material = material
        self.mass_g = float(mass_g)
        self.color_hex = color_hex
        self.kin_group = kin_group
        self.notes = notes
        self.verts: list[tuple[float, float, float]] = []
        self.faces: list[tuple[int, int, int]] = []

    def _add_verts(self, pts) -> int:
        base = len(self.verts)
        for p in pts:
            self.verts.append((round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4)))
        return base

    def add_oriented_box(self, center, ex, ey, ez, sx, sy, sz):
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        corners = []
        for sz_s in (-hz, hz):
            for sy_s in (-hy, hy):
                for sx_s in (-hx, hx):
                    p = v_add(center, v_add(v_mul(ex, sx_s), v_add(v_mul(ey, sy_s), v_mul(ez, sz_s))))
                    corners.append(p)
        b = self._add_verts(corners)
        # Outward-facing CCW triangles for right-handed (ex, ey, ez)
        quads = [
            (0, 2, 3, 1),  # -z
            (4, 5, 7, 6),  # +z
            (0, 1, 5, 4),  # -y
            (2, 6, 7, 3),  # +y
            (0, 4, 6, 2),  # -x
            (1, 3, 7, 5),  # +x
        ]
        for q0, q1, q2, q3 in quads:
            self.faces.append((b + q0, b + q1, b + q2))
            self.faces.append((b + q0, b + q2, b + q3))

    def add_box(self, cx, cy, cz, sx, sy, sz, rot_y_rad=0.0):
        c = rot_y((cx, cy, cz), rot_y_rad) if rot_y_rad else (cx, cy, cz)
        ex = rot_y((1.0, 0.0, 0.0), rot_y_rad)
        ey = (0.0, 1.0, 0.0)
        ez = rot_y((0.0, 0.0, 1.0), rot_y_rad)
        self.add_oriented_box(c, ex, ey, ez, sx, sy, sz)

    def add_cylinder(self, p0, p1, radius: float, segs: int = 20):
        axis = v_sub(p1, p0)
        if v_len(axis) < 1e-6:
            return
        ex, ey, ez = make_basis(axis)
        pts = [p0, p1]
        for i in range(segs):
            a = 2.0 * math.pi * i / segs
            off = v_add(v_mul(ex, radius * math.cos(a)), v_mul(ey, radius * math.sin(a)))
            pts.append(v_add(p0, off))
        for i in range(segs):
            a = 2.0 * math.pi * i / segs
            off = v_add(v_mul(ex, radius * math.cos(a)), v_mul(ey, radius * math.sin(a)))
            pts.append(v_add(p1, off))
        b = self._add_verts(pts)
        c0, c1 = b, b + 1
        r0 = b + 2
        r1 = b + 2 + segs
        for i in range(segs):
            j = (i + 1) % segs
            # Bottom cap (-ez)
            self.faces.append((c0, r0 + j, r0 + i))
            # Top cap (+ez)
            self.faces.append((c1, r1 + i, r1 + j))
            # Side wall
            self.faces.append((r0 + i, r0 + j, r1 + j))
            self.faces.append((r0 + i, r1 + j, r1 + i))

    def add_hex_prism(self, p0, p1, across_flats: float):
        r_corner = (across_flats * 0.5) / math.cos(math.pi / 6.0)
        self.add_cylinder(p0, p1, r_corner, segs=6)

    def add_arc_shell(self, center_z0, length_z, r_in, r_out, ang_start_deg, ang_end_deg,
                      segs: int = 28, rot_y_rad: float = 0.0):
        """Closed watertight thick cylindrical C-shell (cuff) around Z axis, optionally rotated by rot_y_rad."""
        pts = []
        a0 = math.radians(ang_start_deg)
        a1 = math.radians(ang_end_deg)
        z0 = center_z0
        z1 = center_z0 + length_z
        # 4 rings of (segs+1) vertices: 0=in_z0, 1=out_z0, 2=out_z1, 3=in_z1
        for k in range(segs + 1):
            a = a0 + (a1 - a0) * (k / segs)
            ca, sa = math.cos(a), math.sin(a)
            ring = [
                (r_in * ca, r_in * sa, z0),
                (r_out * ca, r_out * sa, z0),
                (r_out * ca, r_out * sa, z1),
                (r_in * ca, r_in * sa, z1),
            ]
            if rot_y_rad:
                ring = [rot_y(p, rot_y_rad) for p in ring]
            pts.extend(ring)
        b = self._add_verts(pts)

        def idx(k, r): return b + k * 4 + r

        for k in range(segs):
            # Bottom annular face (z0, normal -Z)
            self.faces.append((idx(k, 0), idx(k + 1, 0), idx(k + 1, 1)))
            self.faces.append((idx(k, 0), idx(k + 1, 1), idx(k, 1)))
            # Outer curved face (normal +R)
            self.faces.append((idx(k, 1), idx(k + 1, 1), idx(k + 1, 2)))
            self.faces.append((idx(k, 1), idx(k + 1, 2), idx(k, 2)))
            # Top annular face (z1, normal +Z)
            self.faces.append((idx(k, 2), idx(k + 1, 2), idx(k + 1, 3)))
            self.faces.append((idx(k, 2), idx(k + 1, 3), idx(k, 3)))
            # Inner curved face (normal -R)
            self.faces.append((idx(k, 3), idx(k + 1, 3), idx(k + 1, 0)))
            self.faces.append((idx(k, 3), idx(k + 1, 0), idx(k, 0)))

        # Start cap (k = 0)
        self.faces.append((idx(0, 0), idx(0, 1), idx(0, 2)))
        self.faces.append((idx(0, 0), idx(0, 2), idx(0, 3)))
        # End cap (k = segs)
        self.faces.append((idx(segs, 0), idx(segs, 2), idx(segs, 1)))
        self.faces.append((idx(segs, 0), idx(segs, 3), idx(segs, 2)))

    def add_swept_tube(self, centerline: list[tuple[float, float, float]], radius: float, radial_segs: int = 12):
        """Closed watertight swept 3D tube using parallel-transport frames (zero twist)."""
        n = len(centerline)
        if n < 2:
            return
        tangents = []
        for i in range(n):
            if i == 0:
                t = v_norm(v_sub(centerline[1], centerline[0]))
            elif i == n - 1:
                t = v_norm(v_sub(centerline[-1], centerline[-2]))
            else:
                t = v_norm(v_sub(centerline[i + 1], centerline[i - 1]))
            tangents.append(t)

        ex, ey, _ = make_basis(tangents[0])
        rings = []
        for i in range(n):
            t = tangents[i]
            if i > 0:
                # Parallel transport ex onto plane normal to t
                proj = v_sub(ex, v_mul(t, v_dot(ex, t)))
                if v_len(proj) > 1e-6:
                    ex = v_norm(proj)
                else:
                    ex, _, _ = make_basis(t)
                ey = v_norm(v_cross(t, ex))
            ring = []
            for j in range(radial_segs):
                a = 2.0 * math.pi * j / radial_segs
                off = v_add(v_mul(ex, radius * math.cos(a)), v_mul(ey, radius * math.sin(a)))
                ring.append(v_add(centerline[i], off))
            rings.append(ring)

        pts = [centerline[0], centerline[-1]]
        for ring in rings:
            pts.extend(ring)
        b = self._add_verts(pts)
        c_start, c_end = b, b + 1
        r_base = b + 2

        for j in range(radial_segs):
            jn = (j + 1) % radial_segs
            self.faces.append((c_start, r_base + jn, r_base + j))
            last_r = r_base + (n - 1) * radial_segs
            self.faces.append((c_end, last_r + j, last_r + jn))

        for i in range(n - 1):
            r0 = r_base + i * radial_segs
            r1 = r_base + (i + 1) * radial_segs
            for j in range(radial_segs):
                jn = (j + 1) % radial_segs
                self.faces.append((r0 + j, r0 + jn, r1 + jn))
                self.faces.append((r0 + j, r1 + jn, r1 + j))

    def audit_watertight(self) -> int:
        edge_counts = {}
        for a, b, c in self.faces:
            for u, v in ((a, b), (b, c), (c, a)):
                key = (min(u, v), max(u, v))
                edge_counts[key] = edge_counts.get(key, 0) + 1
        return sum(1 for cnt in edge_counts.values() if cnt != 2)

    def centroid_approx(self) -> list[float]:
        if not self.verts:
            return [0.0, 0.0, 0.0]
        sx = sum(v[0] for v in self.verts) / len(self.verts)
        sy = sum(v[1] for v in self.verts) / len(self.verts)
        sz = sum(v[2] for v in self.verts) / len(self.verts)
        return [round(sx, 2), round(sy, 2), round(sz, 2)]

    def tris_world(self):
        return [(self.verts[a], self.verts[b], self.verts[c]) for a, b, c in self.faces]


def cubic_bezier(p0, p1, p2, p3, steps: int = 28) -> list[tuple[float, float, float]]:
    pts = []
    for k in range(steps + 1):
        t = k / steps
        mt = 1.0 - t
        b0, b1, b2, b3 = mt ** 3, 3 * mt * mt * t, 3 * mt * t * t, t ** 3
        pts.append((
            b0 * p0[0] + b1 * p1[0] + b2 * p2[0] + b3 * p3[0],
            b0 * p0[1] + b1 * p1[1] + b2 * p2[1] + b3 * p3[1],
            b0 * p0[2] + b1 * p1[2] + b2 * p2[2] + b3 * p3[2],
        ))
    return pts



def smooth_hose_arc(p0, p3, outward_dir, apex_h: float, steps: int = 28):
    chord = v_norm(v_sub(p3, p0))
    perp = v_sub(outward_dir, v_mul(chord, v_dot(outward_dir, chord)))
    n = v_norm(perp)
    mid = ((p0[0] + p3[0]) * 0.5, (p0[1] + p3[1]) * 0.5, (p0[2] + p3[2]) * 0.5)
    apex = v_add(mid, v_mul(n, apex_h))
    p1 = v_add(p0, v_mul(v_sub(apex, p0), 2.0 / 3.0))
    p2 = v_add(p3, v_mul(v_sub(apex, p3), 2.0 / 3.0))
    return cubic_bezier(p0, p1, p2, p3, steps=steps)

def parse_kicad_pcb(pcb_path: Path) -> dict:
    """Extracts true board dimensions and placed component coordinates from CORTICAL_EXOSLEEVE.kicad_pcb."""
    if not pcb_path.exists():
        return {"parsed": False, "width_mm": 78.0, "height_mm": 54.0, "components": []}

    raw = pcb_path.read_text(encoding="utf-8", errors="replace")
    # Parse Edge.Cuts bounding box
    xs, ys = [], []
    for m in re.finditer(r"\(gr_(?:line|rect)\s+\(start\s+([\d.-]+)\s+([\d.-]+)\)\s+\(end\s+([\d.-]+)\s+([\d.-]+)\)[^)]*Edge\.Cuts", raw, re.DOTALL):
        xs.extend([float(m.group(1)), float(m.group(3))])
        ys.extend([float(m.group(2)), float(m.group(4))])

    comps = []
    for block in raw.split("(footprint ")[1:]:
        at_m = re.search(r"\(at\s+([\d.-]+)\s+([\d.-]+)(?:\s+([\d.-]+))?\)", block)
        ref_m = re.search(r'(?:property\s+"Reference"|fp_text\s+reference)\s+"([^"]+)"', block)
        val_m = re.search(r'(?:property\s+"Value"|fp_text\s+value)\s+"([^"]+)"', block)
        if at_m and ref_m:
            cx, cy = float(at_m.group(1)), float(at_m.group(2))
            rot = float(at_m.group(3)) if at_m.group(3) else 0.0
            comps.append({
                "ref": ref_m.group(1),
                "val": val_m.group(1) if val_m else "",
                "x_mm": cx,
                "y_mm": cy,
                "rot_deg": rot,
            })

    if not xs and comps:
        xs = [c["x_mm"] for c in comps]
        ys = [c["y_mm"] for c in comps]
        pad = 6.0
    else:
        pad = 0.0

    min_x, max_x = (min(xs) - pad, max(xs) + pad) if xs else (0.0, 78.0)
    min_y, max_y = (min(ys) - pad, max(ys) + pad) if ys else (0.0, 54.0)
    w = max(35.0, min(115.0, max_x - min_x))
    h = max(28.0, min(90.0, max_y - min_y))
    cx0, cy0 = 0.5 * (min_x + max_x), 0.5 * (min_y + max_y)

    norm_comps = []
    for c in comps:
        norm_comps.append({
            "ref": c["ref"],
            "val": c["val"],
            "lx_mm": round(c["x_mm"] - cx0, 2),
            "ly_mm": round(c["y_mm"] - cy0, 2),
            "rot_deg": c["rot_deg"],
        })

    return {
        "parsed": True,
        "source": str(pcb_path.as_posix()),
        "width_mm": round(w, 2),
        "height_mm": round(h, 2),
        "component_count": len(norm_comps),
        "components": norm_comps,
    }


def build_full_16_part_assembly():
    th0_deg = ASSEMBLY_PARAMS["theta_ref_deg"]
    th0 = math.radians(th0_deg)
    kin0 = kinematics_at(th0_deg)
    y_lat = ASSEMBLY_PARAMS["y_load_plane_mm"]
    y_rail = ASSEMBLY_PARAMS["y_rail_half_mm"]

    p1x, p1z = ASSEMBLY_PARAMS["p1_clevis_xz_mm"]
    p2x, p2z = kin0["p2_xz_mm"]
    P1 = (p1x, y_lat, p1z)
    P2 = (p2x, y_lat, p2z)
    cyl_dir = v_norm(v_sub(P2, P1))
    L0 = kin0["pin_length_mm"]

    parts: list[SolidPart] = []

    # 1. Proximal Bicep Cuff (Carbon-PETG Shell + 8mm EVA Liner + Strap Bosses)
    p_cuff = SolidPart(
        "01_proximal_cuff_shell_eva", "Ergonomic Interface",
        "Carbon-PETG + 8mm EVA Foam", 118.0, "#334155", "proximal",
        "Anatomical 230-deg bicep C-shell; R_in=46mm, Z=[85, 225]mm"
    )
    p_cuff.add_arc_shell(85.0, 140.0, 46.0, 52.0, -35.0, 215.0, segs=26)
    # Reinforcement strap ribs + lateral clevis saddle pad
    p_cuff.add_arc_shell(95.0, 14.0, 52.0, 55.0, -30.0, 210.0, segs=22)
    p_cuff.add_arc_shell(200.0, 14.0, 52.0, 55.0, -30.0, 210.0, segs=22)
    p_cuff.add_box(-6.0, 53.0, 155.0, 32.0, 6.0, 120.0)
    parts.append(p_cuff)

    # 2. Distal Forearm Cuff (Ergonomic Lightweight Carbon-PETG + EVA Liner)
    d_cuff = SolidPart(
        "02_distal_cuff_shell_eva", "Ergonomic Interface",
        "Carbon-PETG + 8mm EVA Foam", 84.0, "#475569", "distal",
        "Lightweight forearm shell (<85g); R_in=38mm, rotated to reference flexion"
    )
    d_cuff.add_arc_shell(-190.0, 110.0, 38.0, 43.5, -30.0, 210.0, segs=24, rot_y_rad=th0)
    d_cuff.add_arc_shell(-178.0, 12.0, 43.5, 46.0, -25.0, 205.0, segs=20, rot_y_rad=th0)
    d_cuff.add_arc_shell(-102.0, 12.0, 43.5, 46.0, -25.0, 205.0, segs=20, rot_y_rad=th0)
    parts.append(d_cuff)

    # 3. Proximal Dual 6061-T6 Brace Rails + Rear Cylinder Clevis Mount Lug
    p_rails = SolidPart(
        "03_brace_proximal_dual_rails", "Structural Exoskeleton",
        "6061-T6 Aluminum (20x6mm)", 227.1, "#94a3b8", "proximal",
        "Dual lateral/medial rails (6x20x276mm) + 7mm double-shear lug at P1=(-24, 58, 264)mm"
    )
    for sy in (y_rail, -y_rail):
        p_rails.add_box(0.0, sy, 138.0, 20.0, 6.0, 276.0)
        # Circular hinge ear at elbow axis
        p_rails.add_cylinder((0.0, sy - 2.5, 0.0), (0.0, sy + 2.5, 0.0), 14.0, segs=20)
    # Posterior-lateral clevis bracket arm extending from lateral rail to P1
    p_rails.add_box(-12.0, y_rail + 2.0, p1z, 34.0, 8.0, 22.0)
    # Double-shear clevis ears at P1
    p_rails.add_box(p1x, y_lat - 11.6, p1z, 22.0, 7.0, 24.0)
    p_rails.add_box(p1x, y_lat + 11.6, p1z, 22.0, 7.0, 24.0)
    parts.append(p_rails)

    # 4. Distal Dual 6061-T6 Brace Rails + Integral Olecranon Crank Horn + Hard-Stop
    d_rails = SolidPart(
        "04_brace_distal_dual_rails_crank", "Structural Exoskeleton",
        "6061-T6 Aluminum (20x6mm)", 161.2, "#cbd5e1", "distal",
        "Distal uprights + integral crank horn to P2 + 10-deg hyperextension hard-stop"
    )
    for sy in (y_rail - 4.5, -(y_rail - 4.5)):
        d_rails.add_box(0.0, sy, -100.0, 20.0, 6.0, 200.0, rot_y_rad=th0)
        d_rails.add_cylinder((0.0, sy - 2.5, 0.0), (0.0, sy + 2.5, 0.0), 13.5, segs=20)
    # Integral crank web from elbow hinge (0, y_lat, 0) to P2 (rotates with distal group!)
    # Express crank horn in unrotated forearm local coords then rotate by th0
    d2, a2 = ASSEMBLY_PARAMS["p2_local_da_mm"]
    # Unrotated local point of P2 at theta=0 is (x=a2, z=-d2)
    p2_loc = (a2, y_lat, -d2)
    p2_world_chk = rot_y(p2_loc, th0)
    mid_crank = v_mul(p2_world_chk, 0.5)
    c_ez = v_norm(v_sub(p2_world_chk, (0.0, y_lat, 0.0)))
    c_ey = (0.0, 1.0, 0.0)
    c_ex = v_cross(c_ey, c_ez)
    d_rails.add_oriented_box((mid_crank[0], y_lat - 6.0, mid_crank[2]), c_ex, c_ey, c_ez, 18.0, 6.0, v_len((a2, 0.0, -d2)) + 10.0)
    # Double-shear clevis forks at P2 for SI8T/K rod-end
    d_rails.add_oriented_box((p2x, y_lat - 11.6, p2z), c_ex, c_ey, c_ez, 22.0, 7.0, 22.0)
    d_rails.add_oriented_box((p2x, y_lat + 11.6, p2z), c_ex, c_ey, c_ez, 22.0, 7.0, 22.0)
    # 10-deg Extension Hard-Stop Lug on lateral rail
    d_rails.add_box(13.0, y_rail, -16.0, 8.0, 8.0, 12.0, rot_y_rad=th0)
    parts.append(d_rails)

    # 5. Elbow Hinge Hardware (M6 Grade 10.9 Pivot Bolts + Bronze Bushings)
    hinge = SolidPart(
        "05_elbow_hinge_m6_hardware", "Joint Hardware",
        "Grade 10.9 Steel + SAE 841 Bronze", 38.0, "#f59e0b", "proximal",
        "Dual M6 Grade 10.9 pivot bolts, flanged bronze bushings, nyloc nuts"
    )
    for sy in (y_rail, -y_rail):
        s_dir = 1.0 if sy > 0 else -1.0
        hinge.add_cylinder((0.0, sy - 10.0 * s_dir, 0.0), (0.0, sy + 7.0 * s_dir, 0.0), 3.2, segs=16)
        hinge.add_hex_prism((0.0, sy + 4.0 * s_dir, 0.0), (0.0, sy + 9.0 * s_dir, 0.0), 10.0)
        hinge.add_cylinder((0.0, sy - 6.0 * s_dir, 0.0), (0.0, sy + 3.0 * s_dir, 0.0), 6.0, segs=18)
    parts.append(hinge)

    # 6. MAL 20x75 Hydraulic Cylinder Barrel, End-Caps, M22x1.5 Neck & Brass Ports
    cyl_body = SolidPart(
        "06_mal20x75_cylinder_barrel_caps", "Hydraulic Actuation",
        "6061-T6 Barrel + Forged Brass Ports", 215.0, "#38bdf8", "cylinder_body",
        "Airtac MAL 20x75 (25mm OD, 20mm bore, 137mm body) + G1/8 brass Dowty elbows"
    )
    # Rear cap starts 20mm along cyl_dir from P1 (after MAL-20-CA clevis)
    p_rear_cap0 = v_add(P1, v_mul(cyl_dir, 20.0))
    p_rear_cap1 = v_add(P1, v_mul(cyl_dir, 46.0))
    p_front_cap0 = v_add(P1, v_mul(cyl_dir, 131.0))
    p_front_cap1 = v_add(P1, v_mul(cyl_dir, 157.0))
    p_nose = v_add(P1, v_mul(cyl_dir, 169.0))
    # Rear M22x1.5 threaded neck + hex jam nut
    cyl_body.add_cylinder(v_add(P1, v_mul(cyl_dir, 14.0)), p_rear_cap0, 11.0, segs=18)
    cyl_body.add_hex_prism(v_add(P1, v_mul(cyl_dir, 15.0)), v_add(P1, v_mul(cyl_dir, 20.0)), 27.0)
    # Rear cap, precision barrel, front cap, front M22x1.5 nose
    cyl_body.add_cylinder(p_rear_cap0, p_rear_cap1, 13.5, segs=22)
    cyl_body.add_cylinder(p_rear_cap1, p_front_cap0, 12.5, segs=24)
    cyl_body.add_cylinder(p_front_cap0, p_front_cap1, 13.5, segs=22)
    cyl_body.add_cylinder(p_front_cap1, p_nose, 11.0, segs=18)
    # Cap-side & Rod-side G1/8" brass swivel elbows pointing medially-posteriorly toward valve
    port_dir = v_norm((-0.85, -0.52, 0.0))
    cap_port_base = v_add(P1, v_mul(cyl_dir, 33.0))
    cap_port_tip = v_add(cap_port_base, v_mul(port_dir, 18.0))
    rod_port_base = v_add(P1, v_mul(cyl_dir, 144.0))
    rod_port_tip = v_add(rod_port_base, v_mul(port_dir, 18.0))
    cyl_body.add_hex_prism(cap_port_base, v_add(cap_port_base, v_mul(port_dir, 11.0)), 14.0)
    cyl_body.add_cylinder(v_add(cap_port_base, v_mul(port_dir, 10.0)), cap_port_tip, 5.2, segs=14)
    cyl_body.add_hex_prism(rod_port_base, v_add(rod_port_base, v_mul(port_dir, 11.0)), 14.0)
    cyl_body.add_cylinder(v_add(rod_port_base, v_mul(port_dir, 10.0)), rod_port_tip, 5.2, segs=14)
    parts.append(cyl_body)

    # 7. MAL 20x75 Hardened Chrome Piston Rod (8mm dia) + M8 Jam Nut
    p_rod = SolidPart(
        "07_mal20x75_chrome_piston_rod", "Hydraulic Actuation",
        "Hard-Chrome 45# Steel (8mm dia)", 48.0, "#f8fafc", "piston_rod",
        "8mm chrome piston rod stroking live along cylinder axis + M8x1.25 jam nut"
    )
    rod_start = v_add(P2, v_mul(cyl_dir, -125.0))
    rod_tip = v_add(P2, v_mul(cyl_dir, -16.0))
    p_rod.add_cylinder(rod_start, rod_tip, 4.0, segs=18)
    p_rod.add_hex_prism(v_add(P2, v_mul(cyl_dir, -22.0)), v_add(P2, v_mul(cyl_dir, -16.0)), 13.0)
    parts.append(p_rod)

    # 8. MAL-20-CA Rear Clevis + M8 Grade 10.9 Pin
    rear_clev = SolidPart(
        "08_mal20ca_rear_clevis_pin", "Actuator Linkage",
        "Cast Aluminum + M8 Gr 10.9 Pin", 42.0, "#64748b", "proximal",
        "Zero-mod MAL-20-CA rear clevis bolted at P1 with double-shear M8 pin"
    )
    rear_clev.add_cylinder((p1x, y_lat - 15.0, p1z), (p1x, y_lat + 15.0, p1z), 4.0, segs=16)
    rear_clev.add_cylinder((p1x, y_lat - 7.5, p1z), (p1x, y_lat + 7.5, p1z), 9.5, segs=18)
    rear_clev.add_cylinder(P1, v_add(P1, v_mul(cyl_dir, 16.0)), 9.0, segs=16)
    parts.append(rear_clev)

    # 9. SI8T/K Spherical Rod-End Bearing (Eliminates Elbow ICR Rod Galling)
    rod_end = SolidPart(
        "09_si8tk_spherical_rod_end", "Actuator Linkage",
        "Forged Steel + PTFE-Bronze Ball", 46.0, "#e2e8f0", "distal",
        "SI8T/K M8x1.25 spherical eye (+/-13 deg angular float) at P2 crank horn"
    )
    rod_end.add_cylinder((p2x, y_lat - 14.0, p2z), (p2x, y_lat + 14.0, p2z), 4.0, segs=16)
    rod_end.add_cylinder((p2x, y_lat - 6.0, p2z), (p2x, y_lat + 6.0, p2z), 11.0, segs=20)
    rod_end.add_cylinder(P2, v_add(P2, v_mul(cyl_dir, -18.0)), 6.5, segs=14)
    parts.append(rod_end)

    # 10. 2W-040-08-NO Forged Brass Normally-Open Solenoid Valve + DIN Plug
    vx, vy, vz = ASSEMBLY_PARAMS["valve_pos_xyz_mm"]
    valve = SolidPart(
        "10_valve_2w040_08_no_brass_coil", "Hydraulic Control",
        "Forged Brass Body + 12V/24V Coil", 265.0, "#eab308", "proximal",
        "2W-040-08-NO (4.0mm orifice, 0W standby, 24V overdrive) on proximal dorsal rail"
    )
    # Forged brass body & G1/4" hex port bosses along Z
    valve.add_box(vx, vy, vz, 30.0, 26.0, 44.0)
    valve.add_hex_prism((vx, vy, vz + 22.0), (vx, vy, vz + 32.0), 22.0)  # IN Port (+Z)
    valve.add_hex_prism((vx, vy, vz - 32.0), (vx, vy, vz - 22.0), 22.0)  # OUT Port (-Z)
    # Stainless armature tube + encapsulated coil pointing posteriorly (-X)
    valve.add_cylinder((vx - 15.0, vy, vz), (vx - 54.0, vy, vz), 6.5, segs=16)
    valve.add_box(vx - 35.0, vy, vz, 32.0, 34.0, 38.0)
    # DIN 43650A electrical plug on coil side (+Y)
    valve.add_box(vx - 35.0, vy + 24.0, vz, 22.0, 18.0, 22.0)
    # Mounting saddle strap to proximal cuff
    valve.add_box(vx + 16.0, vy, vz, 6.0, 32.0, 34.0)
    parts.append(valve)

    valve_in_port = (vx, vy, vz + 32.0)
    valve_out_port = (vx, vy, vz - 32.0)
    valve_din_plug = (vx - 35.0, vy + 33.0, vz)

    # 11. Pre-Charged 1.5-Bar Micro-Accumulator + Brass Tee + Anti-Cavitation Check Valve
    acc = SolidPart(
        "11_micro_accumulator_check_tee", "Hydraulic Continuity",
        "Brass Tee/Check + 1.5-Bar Spring Piston", 78.0, "#f97316", "proximal",
        "Absorbs 3.77 mL rod volume delta @ 1.5 bar precharge + inline check valve"
    )
    tx, ty, tz = vx + 6.0, vy + 28.0, vz - 54.0
    acc.add_box(tx, ty, tz, 18.0, 18.0, 22.0)  # Brass G1/8 Tee
    acc.add_hex_prism((tx, ty, tz + 11.0), (tx, ty, tz + 30.0), 16.0)  # Inline Check Valve
    # 10mL spring micro-accumulator cylinder beside Tee
    acc.add_cylinder((tx - 4.0, ty - 2.0, tz - 11.0), (tx - 4.0, ty - 2.0, tz - 72.0), 10.5, segs=18)
    acc.add_cylinder((tx - 4.0, ty - 2.0, tz - 72.0), (tx - 4.0, ty - 2.0, tz - 78.0), 12.0, segs=18)
    parts.append(acc)

    # 12. High-Pressure SAE 100R7 Hose (Cap Port -> Valve IN Port, R_min >= 50 mm)
    hp_pts = smooth_hose_arc(cap_port_tip, valve_in_port, (-0.92, 0.38, 0.05), 14.5, steps=32)
    hose_hp = SolidPart(
        "12_hose_hp_sae100r7", "Hydraulic Plumbing",
        "SAE 100R7 1/4-in Thermoplastic (190 bar)", 54.0, "#ef4444", "proximal",
        "High-pressure line (31.83 bar peak, 190 bar rated); zero-inflection arc R_min >= 70mm"
    )
    hose_hp.add_swept_tube(hp_pts, radius=5.0, radial_segs=10)
    parts.append(hose_hp)

    # 13. Low-Pressure Return Hose (Valve OUT -> Tee/Accumulator -> Rod Port)
    lp_pts = smooth_hose_arc(valve_out_port, rod_port_tip, (-0.92, 0.38, -0.05), 15.5, steps=32)
    hose_lp = SolidPart(
        "13_hose_lp_sae100r7", "Hydraulic Plumbing",
        "SAE 100R7 1/4-in Return Line", 52.0, "#3b82f6", "proximal",
        "Low-pressure return line coupled to 1.5-bar micro-accumulator"
    )
    hose_lp.add_swept_tube(lp_pts, radius=5.0, radial_segs=10)
    parts.append(hose_lp)

    # 14. REAL KiCad PCB Assembly (Parsed Directly from CORTICAL_EXOSLEEVE.kicad_pcb!)
    pcb_info = parse_kicad_pcb(Path("hardware/pcb/CORTICAL_EXOSLEEVE.kicad_pcb"))
    px, py, pz = ASSEMBLY_PARAMS["pcb_pos_xyz_mm"]
    # Mount board on anterior-proximal cuff shell (outer surface at X ~ +55mm)
    bx, by, bz = 58.0, 0.0, 158.0
    # Clamp physical envelope to actual board (scaled 1:1 mm; oriented along Z=length, Y=width, X=normal)
    bw = pcb_info["width_mm"]
    bh = pcb_info["height_mm"]
    pcb_part = SolidPart(
        "14_kicad_pcb_true_3d_assembly", "Embedded Avionics",
        "FR4 2-Layer PCB + Real KiCad BOM + PETG Case", 94.0, "#10b981", "proximal",
        f"Parsed live from CORTICAL_EXOSLEEVE.kicad_pcb ({bw}x{bh}mm, {pcb_info['component_count']} components)"
    )
    # Vented PETG base cradle bolted to anterior proximal cuff
    pcb_part.add_box(bx - 4.0, by, bz, 4.0, bh + 8.0, bw + 8.0)
    # Actual 1.6mm FR4 board
    pcb_part.add_box(bx, by, bz, 1.6, bh, bw)

    # Place REAL parsed KiCad footprints onto the FR4 board surface (+X face)
    placed_refs = set()
    for c in pcb_info["components"]:
        ref = c["ref"]
        val = c["val"].upper()
        # Map KiCad (lx, ly) -> world (y = by + ly, z = bz + lx) clamped inside board
        cy_w = by + max(-bh * 0.45, min(bh * 0.45, c["ly_mm"]))
        cz_w = bz + max(-bw * 0.45, min(bw * 0.45, c["lx_mm"]))
        if ref in ("J1", "J3") and "ESP32" not in placed_refs:
            placed_refs.add("ESP32")
            # Full ESP32-S3 DevKitC-1 module (54 x 25.4 x 11mm with RF shield)
            pcb_part.add_box(bx + 6.5, cy_w, cz_w, 10.0, 25.4, 52.0)
            pcb_part.add_box(bx + 12.2, cy_w, cz_w + 10.0, 2.5, 16.0, 18.0)  # RF shield can
        elif ref == "C3":
            # 1000uF / 35V Energy Tank Electrolytic Cylinder (dia 13mm x 21mm tall)
            pcb_part.add_cylinder((bx + 0.8, cy_w, cz_w), (bx + 21.8, cy_w, cz_w), 6.5, segs=16)
        elif ref == "Q1":
            # IRLZ44N TO-220 MOSFET vertical tab
            pcb_part.add_box(bx + 9.5, cy_w, cz_w, 17.0, 10.2, 4.6)
        elif ref in ("U3", "U4"):
            # MP1584EN Buck / MT3608 Boost modules
            pcb_part.add_box(bx + 5.5, cy_w, cz_w, 9.0, 17.0, 24.0)
        elif ref in ("J2", "J4"):
            # Screw terminal blocks
            pcb_part.add_box(bx + 6.0, cy_w, cz_w, 10.5, 15.0 if ref == "J2" else 10.0, 8.0)
        elif ref == "J5":
            # DC Barrel Jack
            pcb_part.add_box(bx + 6.2, cy_w, cz_w, 11.0, 9.0, 14.5)
        elif ref in ("U2", "U5"):
            # INA333 / MCP6001 precision AFE ICs
            pcb_part.add_box(bx + 1.8, cy_w, cz_w, 2.0, 5.0, 5.0)
        elif ref in ("D1", "D2", "D4"):
            # UF4007 / 1N5355B 5W Zener axial cylinder
            pcb_part.add_cylinder((bx + 3.5, cy_w - 5.0, cz_w), (bx + 3.5, cy_w + 5.0, cz_w), 2.4, segs=10)
        elif ref.startswith(("R", "C")):
            pcb_part.add_box(bx + 2.0, cy_w, cz_w, 2.4, 3.0, 6.5)

    # Protective low-profile perimeter enclosure walls (open top view of real PCB!)
    pcb_part.add_box(bx + 8.0, by - (bh * 0.5 + 3.0), bz, 18.0, 2.5, bw + 8.0)
    pcb_part.add_box(bx + 8.0, by + (bh * 0.5 + 3.0), bz, 18.0, 2.5, bw + 8.0)
    pcb_part.add_box(bx + 8.0, by, bz - (bw * 0.5 + 3.0), 18.0, bh + 8.0, 2.5)
    pcb_part.add_box(bx + 8.0, by, bz + (bw * 0.5 + 3.0), 18.0, bh + 8.0, 2.5)
    parts.append(pcb_part)

    # 15. 3S 11.1V 2200mAh LiPo Counterbalance Pack (Medial-Proximal Side, Y=-66mm)
    lx, ly, lz = ASSEMBLY_PARAMS["lipo_pos_xyz_mm"]
    lipo = SolidPart(
        "15_lipo_3s_2200mah_counterbalance", "Power & Counterbalance",
        "3S 11.1V 2200mAh LiPo + Al Cradle", 188.0, "#6366f1", "proximal",
        "Medial counterbalance offsetting lateral cylinder+valve roll torque"
    )
    lipo.add_box(lx, ly, lz, 34.0, 23.0, 105.0)
    lipo.add_box(lx, ly + 12.5, lz, 38.0, 3.0, 110.0)  # Retention cradle
    parts.append(lipo)

    # 16. Shielded Valve Drive Harness (PCB J4 -> Valve DIN) + sEMG Bicep Lead (J2 -> Electrodes)
    harness = SolidPart(
        "16_wiring_harness_semg_leads", "Electrical Interconnect",
        "18 AWG Twisted Valve Pair + Shielded sEMG", 28.0, "#ec4899", "proximal",
        "Star-ground shielded harness connecting PCB J4->Valve DIN, J5->LiPo, J2->sEMG pads"
    )
    w_valve = cubic_bezier(
        (bx + 6.0, by + bh * 0.45, bz - 10.0),
        (bx - 10.0, by + 68.0, bz + 12.0),
        (valve_din_plug[0] + 22.0, valve_din_plug[1] + 24.0, valve_din_plug[2] + 6.0),
        valve_din_plug,
        steps=20,
    )
    w_power = cubic_bezier(
        (lx + 10.0, ly, lz + 52.0),
        (36.0, ly - 8.0, lz + 64.0),
        (bx + 4.0, -bh * 0.5, bz + 34.0),
        (bx + 6.0, -bh * 0.35, bz + 20.0),
        steps=18,
    )
    harness.add_swept_tube(w_valve, radius=2.3, radial_segs=8)
    harness.add_swept_tube(w_power, radius=2.6, radial_segs=8)
    # 3x Ag/AgCl sEMG differential surface electrode discs on anterior bicep skin (R=45mm)
    for ez in (120.0, 145.0, 170.0):
        harness.add_cylinder((44.0, -14.0, ez), (47.5, -14.0, ez), 6.0, segs=14)
    parts.append(harness)

    hose_geom = {
        "hp_pts": [[round(v, 2) for v in p] for p in hp_pts],
        "lp_pts": [[round(v, 2) for v in p] for p in lp_pts],
        "cap_port_tip": [round(v, 2) for v in cap_port_tip],
        "rod_port_tip": [round(v, 2) for v in rod_port_tip],
        "valve_in_port": [round(v, 2) for v in valve_in_port],
        "valve_out_port": [round(v, 2) for v in valve_out_port],
    }
    return parts, hose_geom, pcb_info, kin0


def write_multi_body_obj(parts: list[SolidPart], path: Path):
    lines = ["# Cortical Exosleeve True 16-Component Full Actuation Assembly (mm)"]
    v_offset = 1
    for part in parts:
        lines.append(f"o {part.name}")
        lines.append(f"g {part.kin_group}")
        lines.append(f"usemtl {part.color_hex}")
        for vx, vy, vz in part.verts:
            lines.append(f"v {vx:.3f} {vy:.3f} {vz:.3f}")
        for a, b, c in part.faces:
            lines.append(f"f {a + v_offset} {b + v_offset} {c + v_offset}")
        v_offset += len(part.verts)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_binary_stl(parts: list[SolidPart], path: Path):
    all_tris = []
    for p in parts:
        all_tris.extend(p.tris_world())
    header = b"Cortical Exosleeve 16-Part Full Assembly (mm)".ljust(80, b" ")
    out = bytearray(header)
    out.extend(struct.pack("<I", len(all_tris)))
    for v0, v1, v2 in all_tris:
        n = v_norm(v_cross(v_sub(v1, v0), v_sub(v2, v0)))
        out.extend(struct.pack("<12fH", n[0], n[1], n[2],
                               v0[0], v0[1], v0[2], v1[0], v1[1], v1[2], v2[0], v2[1], v2[2], 0))
    path.write_bytes(bytes(out))


def write_assembly_step(parts: list[SolidPart], path: Path):
    """ISO-10303-21 AP214 faceted B-Rep STEP multi-body export."""
    lines = [
        "ISO-10303-21;",
        "HEADER;",
        "FILE_DESCRIPTION(('Cortical Exosleeve 16-Part Actuation Assembly'),'2;1');",
        "FILE_NAME('00_full_actuation_assembly.step','2026-12-09T00:00:00',('Cortical Exosleeve'),('Hardware-as-Code'),'','','');",
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));",
        "ENDSEC;",
        "DATA;",
        "#10=APPLICATION_CONTEXT('automotive design');",
        "#11=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#10);",
        "#12=PRODUCT_CONTEXT('',#10,'mechanical');",
        "#13=PRODUCT('Cortical_Exosleeve_Full_Assembly','Cortical_Exosleeve_Full_Assembly','',(#12));",
        "#14=PRODUCT_DEFINITION_FORMATION('','',#13);",
        "#15=PRODUCT_DEFINITION('design','',#14,#16);",
        "#16=PRODUCT_DEFINITION_CONTEXT('part definition',#10,'design');",
        "#17=PRODUCT_DEFINITION_SHAPE('','',#15);",
        "#18=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#19))GLOBAL_UNIT_ASSIGNED_CONTEXT((#20,#21,#22))REPRESENTATION_CONTEXT('3D',''));",
        "#19=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#20,'distance_accuracy_value','');",
        "#20=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));",
        "#21=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));",
        "#22=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());",
        "#23=CARTESIAN_POINT('',(0.,0.,0.));",
        "#24=DIRECTION('',(0.,0.,1.));",
        "#25=DIRECTION('',(1.,0.,0.));",
        "#26=AXIS2_PLACEMENT_3D('',#23,#24,#25);",
    ]
    eid = 100
    solid_refs = []
    # Export bounding B-Rep prisms per part for fast lightweight STEP import in Fusion/FreeCAD
    for part in parts:
        xs = [v[0] for v in part.verts]
        ys = [v[1] for v in part.verts]
        zs = [v[2] for v in part.verts]
        x0, x1 = min(xs), max(xs)
        y0, y1 = min(ys), max(ys)
        z0, z1 = min(zs), max(zs)
        corners = [
            (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
        ]
        p_ids = []
        for cx, cy, cz in corners:
            lines.append(f"#{eid}=CARTESIAN_POINT('',({cx:.3f},{cy:.3f},{cz:.3f}));")
            p_ids.append(eid)
            eid += 1
        quads = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        f_ids = []
        for q in quads:
            pl_id = eid
            lines.append(f"#{pl_id}=POLY_LOOP('',({','.join(f'#{p_ids[k]}' for k in q)}));")
            eid += 1
            fb_id = eid
            lines.append(f"#{fb_id}=FACE_OUTER_BOUND('',#{pl_id},.T.);")
            eid += 1
            ff_id = eid
            lines.append(f"#{ff_id}=FACE('',(#{fb_id}));")
            f_ids.append(ff_id)
            eid += 1
        sh_id = eid
        lines.append(f"#{sh_id}=CLOSED_SHELL('{part.name}',({','.join(f'#{i}' for i in f_ids)}));")
        eid += 1
        br_id = eid
        lines.append(f"#{br_id}=FACETED_BREP('{part.name}',#{sh_id});")
        solid_refs.append(f"#{br_id}")
        eid += 1

    abid, sdid = eid, eid + 1
    lines.append(f"#{abid}=FACETED_BREP_SHAPE_REPRESENTATION('Full_Assembly',({','.join(solid_refs)},#26),#18);")
    lines.append(f"#{sdid}=SHAPE_DEFINITION_REPRESENTATION(#17,#{abid});")
    lines.append("ENDSEC;")
    lines.append("END-ISO-10303-21;")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def export_full_assembly() -> dict:
    parts, hose_geom, pcb_info, kin0 = build_full_16_part_assembly()
    bom_rows = []
    total_tris = 0
    total_nm = 0
    for p in parts:
        nm = p.audit_watertight()
        total_nm += nm
        total_tris += len(p.faces)
        com = p.centroid_approx()
        bom_rows.append({
            "name": p.name,
            "subsystem": p.subsystem,
            "material": p.material,
            "mass_g": p.mass_g,
            "triangles": len(p.faces),
            "non_manifold_edges": nm,
            "com_mm": com,
            "kin_group": p.kin_group,
            "segment": "Distal (Forearm)" if p.kin_group == "distal" else "Proximal (Upper Arm)",
            "color": p.color_hex,
            "notes": p.notes,
        })

    for folder in (Path("hardware/cad/exports"), Path("portal/cad")):
        folder.mkdir(parents=True, exist_ok=True)
        write_multi_body_obj(parts, folder / "00_full_actuation_assembly.obj")
        write_binary_stl(parts, folder / "00_full_actuation_assembly.stl")
        write_assembly_step(parts, folder / "00_full_actuation_assembly.step")

    meta = {
        "params": ASSEMBLY_PARAMS,
        "kin_ref": kin0,
        "kicad_pcb": pcb_info,
        "total_components": len(parts),
        "total_triangles": total_tris,
        "total_non_manifold_edges": total_nm,
        "bom": bom_rows,
        "hose_geom": hose_geom,
        "files": {
            "obj_url": "./cad/00_full_actuation_assembly.obj",
            "stl_url": "./cad/00_full_actuation_assembly.stl",
            "step_url": "./cad/00_full_actuation_assembly.step",
        },
    }
    Path("hardware/cad/exports/full_assembly_manifest.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    return meta


if __name__ == "__main__":
    m = export_full_assembly()
    print(f"[CAD FULL ASSEMBLY] {m['total_components']} components | {m['total_triangles']:,} triangles | "
          f"non-manifold={m['total_non_manifold_edges']} | KiCad PCB={m['kicad_pcb']['width_mm']}x{m['kicad_pcb']['height_mm']}mm ({m['kicad_pcb']['component_count']} parts)")
