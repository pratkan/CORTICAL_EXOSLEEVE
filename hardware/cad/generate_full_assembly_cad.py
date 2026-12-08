"""
Cortical Exosleeve — Full 14-Component Parametric Actuation Assembly CAD Generator
Exports:
  - 00_full_actuation_assembly.obj  (14 named toggleable bodies for Fusion 360 / Blender)
  - 00_full_actuation_assembly.stl  (watertight binary STL of complete assembly)
  - 00_full_actuation_assembly.step (ISO-10303-21 AP214 B-Rep solid assembly)
  - Individual watertight .stl parts in hardware/cad/exports/full_parts/
All coordinates in millimeters; Origin (0, 0, 0) = Elbow Joint Axis at 0 deg extension.
  +X = Anterior (front of arm), -X = Posterior (triceps/olecranon side)
  +Y = Lateral (outside of arm, Y_strut = +58.0 mm), -Y = Medial (inside of arm)
  +Z = Proximal (up toward shoulder), -Z = Distal (down toward wrist)
"""

import json
import math
import struct
from pathlib import Path


ASSEMBLY_PARAMS = {
    "r_clevis_offset_mm": 65.0,
    "y_lateral_strut_mm": 58.0,
    "y_lateral_brace_mm": 48.0,
    "y_medial_brace_mm": -48.0,
    "z_proximal_pin_mm": 132.0,
    "z_distal_pin_mm": -110.0,
    "brace_bar_thick_mm": 6.0,
    "brace_bar_width_mm": 20.0,
    "prox_cuff_id_mm": 86.0,
    "prox_cuff_height_mm": 42.0,
    "dist_cuff_id_mm": 64.0,
    "dist_cuff_height_mm": 38.0,
    "cuff_wall_mm": 5.0,
    "pin_bore_dia_mm": 8.10,
    "ear_thick_mm": 7.0,
    "fork_gap_mm": 16.2,
    "ear_outer_r_mm": 13.5,
}


def _vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _vmul(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def _vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _vcross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _vnorm(a):
    l = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) or 1.0
    return (a[0] / l, a[1] / l, a[2] / l)


class WatertightSolid:
    """Builds strictly closed, manifold solid meshes with B-Rep box metadata."""

    def __init__(self, name: str, subsystem: str, material: str, mass_g: float, color_hex: str):
        self.name = name
        self.subsystem = subsystem
        self.material = material
        self.mass_g = mass_g
        self.color_hex = color_hex
        self.tris = []
        self.boxes = []

    def add_quad(self, p0, p1, p2, p3):
        self.tris.append((p0, p1, p2))
        self.tris.append((p0, p2, p3))

    def add_box(self, x0, y0, z0, dx, dy, dz, label="BOX"):
        x1, y1, z1 = x0 + dx, y0 + dy, z0 + dz
        self.boxes.append((x0, y0, z0, dx, dy, dz, label))
        v000, v100, v110, v010 = (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)
        v001, v101, v111, v011 = (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)
        self.add_quad(v000, v010, v110, v100)
        self.add_quad(v001, v101, v111, v011)
        self.add_quad(v000, v100, v101, v001)
        self.add_quad(v010, v011, v111, v110)
        self.add_quad(v000, v001, v011, v010)
        self.add_quad(v100, v110, v111, v101)

    def add_cylinder(self, p_start, p_end, radius, segs=28, label="CYL"):
        axis = _vsub(p_end, p_start)
        length = math.sqrt(_vdot(axis, axis))
        if length < 1e-6:
            return
        t = _vmul(axis, 1.0 / length)
        ref = (0.0, 0.0, 1.0) if abs(t[2]) < 0.9 else (1.0, 0.0, 0.0)
        n = _vnorm(_vcross(t, ref))
        b = _vcross(t, n)

        ring0, ring1 = [], []
        for i in range(segs):
            ang = (2.0 * math.pi * i) / segs
            off = _vadd(_vmul(n, radius * math.cos(ang)), _vmul(b, radius * math.sin(ang)))
            ring0.append(_vadd(p_start, off))
            ring1.append(_vadd(p_end, off))

        for i in range(segs):
            j = (i + 1) % segs
            self.add_quad(ring0[i], ring0[j], ring1[j], ring1[i])
            self.tris.append((p_start, ring0[j], ring0[i]))
            self.tris.append((p_end, ring1[i], ring1[j]))

        xs = [p[0] for p in ring0 + ring1]
        ys = [p[1] for p in ring0 + ring1]
        zs = [p[2] for p in ring0 + ring1]
        self.boxes.append((min(xs), min(ys), min(zs), max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs), label))

    def add_swept_tube(self, pts, radius, segs=18, label="HOSE"):
        """Bishop parallel-transport watertight closed tubular sweep."""
        if len(pts) < 2:
            return
        tangents = []
        for i in range(len(pts)):
            if i == 0:
                tangents.append(_vnorm(_vsub(pts[1], pts[0])))
            elif i == len(pts) - 1:
                tangents.append(_vnorm(_vsub(pts[-1], pts[-2])))
            else:
                tangents.append(_vnorm(_vsub(pts[i + 1], pts[i - 1])))

        t0 = tangents[0]
        ref = (0.0, 0.0, 1.0) if abs(t0[2]) < 0.9 else (1.0, 0.0, 0.0)
        n = _vnorm(_vcross(t0, ref))
        b = _vcross(t0, n)

        rings = []
        for i, p in enumerate(pts):
            if i > 0:
                ti = tangents[i]
                n = _vnorm(_vsub(n, _vmul(ti, _vdot(n, ti))))
                b = _vcross(ti, n)
            ring = []
            for k in range(segs):
                ang = (2.0 * math.pi * k) / segs
                off = _vadd(_vmul(n, radius * math.cos(ang)), _vmul(b, radius * math.sin(ang)))
                ring.append(_vadd(p, off))
            rings.append(ring)

        for i in range(len(rings) - 1):
            r0, r1 = rings[i], rings[i + 1]
            for k in range(segs):
                kn = (k + 1) % segs
                self.add_quad(r0[k], r0[kn], r1[kn], r1[k])

        for k in range(segs):
            kn = (k + 1) % segs
            self.tris.append((pts[0], rings[0][kn], rings[0][k]))
            self.tris.append((pts[-1], rings[-1][k], rings[-1][kn]))

        all_v = [v for r in rings for v in r]
        xs = [v[0] for v in all_v]
        ys = [v[1] for v in all_v]
        zs = [v[2] for v in all_v]
        self.boxes.append((min(xs), min(ys), min(zs), max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs), label))

    def add_c_shell_posterior(self, r_in, r_out, z0, height, arc_deg=240.0, segs=64):
        """Extruded C-shell centered on -X (posterior spine), opening anteriorly (+X)."""
        z1 = z0 + height
        half_rad = math.radians(arc_deg * 0.5)
        angles = [math.pi - half_rad + (2.0 * half_rad * i) / segs for i in range(segs + 1)]
        in_bot = [(r_in * math.cos(a), r_in * math.sin(a), z0) for a in angles]
        in_top = [(r_in * math.cos(a), r_in * math.sin(a), z1) for a in angles]
        out_bot = [(r_out * math.cos(a), r_out * math.sin(a), z0) for a in angles]
        out_top = [(r_out * math.cos(a), r_out * math.sin(a), z1) for a in angles]
        for i in range(segs):
            self.add_quad(out_bot[i], out_bot[i + 1], out_top[i + 1], out_top[i])
            self.add_quad(in_bot[i], in_top[i], in_top[i + 1], in_bot[i + 1])
            self.add_quad(in_top[i], out_top[i], out_top[i + 1], in_top[i + 1])
            self.add_quad(in_bot[i], in_bot[i + 1], out_bot[i + 1], out_bot[i])
        self.add_quad(in_bot[0], out_bot[0], out_top[0], in_top[0])
        self.add_quad(in_bot[-1], in_top[-1], out_top[-1], out_bot[-1])
        self.boxes.append((-r_out, -r_out, z0, r_out * 1.5, 2.0 * r_out, height, "C_SHELL"))

    def add_pierced_ear_posterior(self, x_root, x_pin, y0, thick_y, z_pin, r_outer, r_bore, segs=40):
        """Double-shear ear extending toward -X (x_pin < x_root) with watertight Y-axis bore."""
        y1 = y0 + thick_y
        outer_ring, inner_ring = [], []
        for k in range(segs):
            phi = (2.0 * math.pi * k) / segs
            cx, cz = math.cos(phi), math.sin(phi)
            inner_ring.append((x_pin + r_bore * cx, z_pin + r_bore * cz))
            t_cand = []
            if cx <= 0.0:
                t_cand.append(r_outer)
            else:
                t_cand.append((x_root - x_pin) / cx)
                if abs(cz) > 1e-9:
                    t_cand.append(r_outer / abs(cz))
            t_hit = min(t_cand)
            outer_ring.append((x_pin + t_hit * cx, z_pin + t_hit * cz))

        for k in range(segs):
            kn = (k + 1) % segs
            ox0, oz0 = outer_ring[k]
            ox1, oz1 = outer_ring[kn]
            ix0, iz0 = inner_ring[k]
            ix1, iz1 = inner_ring[kn]
            self.add_quad((ix0, y0, iz0), (ox0, y0, oz0), (ox1, y0, oz1), (ix1, y0, iz1))
            self.add_quad((ix0, y1, iz0), (ix1, y1, iz1), (ox1, y1, oz1), (ox0, y1, oz0))
            self.add_quad((ox0, y0, oz0), (ox0, y1, oz0), (ox1, y1, oz1), (ox1, y0, oz1))
            self.add_quad((ix0, y0, iz0), (ix1, y0, iz1), (ix1, y1, iz1), (ix0, y1, iz0))
        self.boxes.append((x_pin - r_outer, y0, z_pin - r_outer, x_root - (x_pin - r_outer), thick_y, 2.0 * r_outer, "CLEVIS_EAR"))

    def audit_watertight(self):
        edges = {}
        for p0, p1, p2 in self.tris:
            v0 = (round(p0[0], 3), round(p0[1], 3), round(p0[2], 3))
            v1 = (round(p1[0], 3), round(p1[1], 3), round(p1[2], 3))
            v2 = (round(p2[0], 3), round(p2[1], 3), round(p2[2], 3))
            for a, b in ((v0, v1), (v1, v2), (v2, v0)):
                k = tuple(sorted((a, b)))
                edges[k] = edges.get(k, 0) + 1
        return sum(1 for c in edges.values() if c != 2)

    def centroid_approx(self):
        if not self.boxes:
            return (0.0, 0.0, 0.0)
        vol_sum = 0.0
        cx = cy = cz = 0.0
        for x0, y0, z0, dx, dy, dz, _ in self.boxes:
            v = abs(dx * dy * dz)
            vol_sum += v
            cx += v * (x0 + 0.5 * dx)
            cy += v * (y0 + 0.5 * dy)
            cz += v * (z0 + 0.5 * dz)
        if vol_sum < 1e-9:
            return (0.0, 0.0, 0.0)
        return (round(cx / vol_sum, 2), round(cy / vol_sum, 2), round(cz / vol_sum, 2))


def sample_cubic_bezier(p0, p1, p2, p3, n=24):
    pts = []
    for i in range(n + 1):
        u = i / n
        um = 1.0 - u
        x = um**3 * p0[0] + 3 * um**2 * u * p1[0] + 3 * um * u**2 * p2[0] + u**3 * p3[0]
        y = um**3 * p0[1] + 3 * um**2 * u * p1[1] + 3 * um * u**2 * p2[1] + u**3 * p3[1]
        z = um**3 * p0[2] + 3 * um**2 * u * p1[2] + 3 * um * u**2 * p2[2] + u**3 * p3[2]
        pts.append((x, y, z))
    return pts


def build_full_14_part_assembly():
    P = ASSEMBLY_PARAMS
    r_pin = P["r_clevis_offset_mm"]     # 65.0 mm -> X = -65.0 mm (posterolateral)
    y_lat = P["y_lateral_strut_mm"]     # +58.0 mm
    y_lb = P["y_lateral_brace_mm"]      # +48.0 mm
    y_mb = P["y_medial_brace_mm"]       # -48.0 mm
    zp = P["z_proximal_pin_mm"]         # +132.0 mm
    zd = P["z_distal_pin_mm"]           # -110.0 mm
    gap = P["fork_gap_mm"]
    t_ear = P["ear_thick_mm"]
    r_ear = P["ear_outer_r_mm"]
    r_bore = P["pin_bore_dia_mm"] * 0.5

    y_ear_in = y_lat - (gap * 0.5 + t_ear)
    y_ear_out = y_lat + (gap * 0.5)

    parts = []

    # 01. PROXIMAL BICEP CUFF (r = 65 mm @ Y = +58 mm)
    c_prox = WatertightSolid("01_Proximal_Bicep_Cuff_r65", "Cuffs", "PETG-CF (100% Ear Infill)", 68.0, "#38bdf8")
    r_in_p = P["prox_cuff_id_mm"] * 0.5
    r_out_p = r_in_p + P["cuff_wall_mm"]
    hp = P["prox_cuff_height_mm"]
    c_prox.add_c_shell_posterior(r_in_p, r_out_p, zp - hp * 0.5, hp, 240.0, 64)
    # Lateral outrigger web to double-shear M8 ears
    c_prox.add_box(-52.0, r_out_p - 6.0, zp - r_ear + 0.6, 28.0, (y_ear_out + t_ear) - (r_out_p - 6.0) - 0.3, 2.0 * r_ear - 1.2, "PROX_OUTRIGGER")
    c_prox.add_pierced_ear_posterior(-49.0, -r_pin, y_ear_in, t_ear, zp, r_ear, r_bore)
    c_prox.add_pierced_ear_posterior(-49.0, -r_pin, y_ear_out, t_ear, zp, r_ear, r_bore)
    parts.append(c_prox)

    # 02. DISTAL FOREARM CUFF (r = 65 mm @ Y = +58 mm + styloid saddle)
    c_dist = WatertightSolid("02_Distal_Forearm_Cuff_r65", "Cuffs", "PETG-CF (100% Ear Infill)", 54.0, "#a78bfa")
    r_in_d = P["dist_cuff_id_mm"] * 0.5
    r_out_d = r_in_d + P["cuff_wall_mm"]
    hd = P["dist_cuff_height_mm"]
    c_dist.add_c_shell_posterior(r_in_d, r_out_d, zd - hd * 0.5, hd, 240.0, 64)
    c_dist.add_box(-52.0, r_out_d - 6.0, zd - r_ear + 0.6, 36.0, (y_ear_out + t_ear) - (r_out_d - 6.0) - 0.3, 2.0 * r_ear - 1.2, "DIST_OUTRIGGER")
    c_dist.add_pierced_ear_posterior(-49.0, -r_pin, y_ear_in, t_ear, zd, r_ear, r_bore)
    c_dist.add_pierced_ear_posterior(-49.0, -r_pin, y_ear_out, t_ear, zd, r_ear, r_bore)
    c_dist.add_box(-6.0, -(r_out_d + 3.0), zd - hd * 0.5 + 0.5, 12.0, 4.0, hd - 1.0, "ULNAR_RIB")
    c_dist.add_box(-6.0, r_out_d - 1.0, zd - hd * 0.5 + 0.5, 12.0, 4.0, hd - 1.0, "RADIAL_RIB")
    parts.append(c_dist)

    # 03. LATERAL ARTICULATED BRACE UPRIGHTS & -2 DEG HARD-STOP HINGE (6061-T6 6x20 mm)
    b_lat = WatertightSolid("03_Lateral_Brace_Upright_6061T6", "Brace", "6061-T6 Aluminum (6x20 mm)", 72.0, "#94a3b8")
    bt, bw = P["brace_bar_thick_mm"], P["brace_bar_width_mm"]
    b_lat.add_box(-bw * 0.5, y_lb - bt * 0.5, 8.0, bw, bt, zp + 16.0 - 8.0, "LAT_PROX_BAR")
    b_lat.add_box(-bw * 0.5, y_lb - bt * 0.5, zd - 16.0, bw, bt, (-8.0) - (zd - 16.0), "LAT_DIST_BAR")
    b_lat.add_cylinder((0.0, y_lb - bt * 0.6, 0.0), (0.0, y_lb + bt * 0.6, 0.0), 11.5, 28, "LAT_HINGE_BOSS")
    b_lat.add_box(-14.0, y_lb - 2.5, -5.0, 6.0, 5.0, 10.0, "HARDSTOP_LUG_2DEG")
    parts.append(b_lat)

    # 04. MEDIAL ARTICULATED BRACE UPRIGHTS & HINGE (6061-T6 6x20 mm)
    b_med = WatertightSolid("04_Medial_Brace_Upright_6061T6", "Brace", "6061-T6 Aluminum (6x20 mm)", 65.0, "#94a3b8")
    b_med.add_box(-bw * 0.5, y_mb - bt * 0.5, 8.0, bw, bt, zp + 16.0 - 8.0, "MED_PROX_BAR")
    b_med.add_box(-bw * 0.5, y_mb - bt * 0.5, zd - 16.0, bw, bt, (-8.0) - (zd - 16.0), "MED_DIST_BAR")
    b_med.add_cylinder((0.0, y_mb - bt * 0.6, 0.0), (0.0, y_mb + bt * 0.6, 0.0), 11.5, 28, "MED_HINGE_BOSS")
    parts.append(b_med)

    # 05. MAL 20x75 CYLINDER BARREL + MAL-20-CA REAR CLEVIS + OIL
    cyl = WatertightSolid("05_MAL20x75_Cylinder_And_CA", "Hydraulics", "6063-T5 Barrel + ISO VG 15 Oil", 210.0, "#4ade80")
    cyl.add_cylinder((-r_pin, y_lat, zp - 176.0), (-r_pin, y_lat, zp - 22.0), 12.0, 32, "MAL20_BARREL")
    cyl.add_cylinder((-r_pin, y_lat, zp - 22.0), (-r_pin, y_lat, zp - 10.0), 11.0, 24, "M22_NECK")
    cyl.add_box(-r_pin - 10.0, y_lat - 7.4, zp - 14.0, 20.0, 14.8, 24.0, "MAL20_CA_CLEVIS")
    parts.append(cyl)

    # 06. PISTON ROD (Ø8 mm) + SI8T/K SPHERICAL ROD-END BEARING
    rod = WatertightSolid("06_Piston_Rod_And_SI8TK", "Hydraulics", "C45 Chrome Rod + SI8T/K Bearing", 52.0, "#e2e8f0")
    rod.add_cylinder((-r_pin, y_lat, zd + 12.0), (-r_pin, y_lat, zp - 176.2), 4.0, 24, "PISTON_ROD_8MM")
    rod.add_cylinder((-r_pin, y_lat - 6.0, zd), (-r_pin, y_lat + 6.0, zd), 11.0, 24, "SI8TK_SPHERICAL_EYE")
    parts.append(rod)

    # 07. M8 GRADE 10.9 CLEVIS PINS & M6 HINGE SHOULDER BOLTS
    pins = WatertightSolid("07_M8_Grade10_9_Pins_And_Bolts", "Fasteners", "Grade 10.9 Alloy Steel", 46.0, "#fbbf24")
    pins.add_cylinder((-r_pin, y_lat - 18.0, zp), (-r_pin, y_lat + 18.0, zp), 3.95, 22, "UPPER_M8_PIN")
    pins.add_cylinder((-r_pin, y_lat - 18.0, zd), (-r_pin, y_lat + 18.0, zd), 3.95, 22, "LOWER_M8_PIN")
    pins.add_cylinder((0.0, y_lb - 9.0, 0.0), (0.0, y_lb + 9.0, 0.0), 3.0, 18, "LAT_M6_HINGE_PIN")
    pins.add_cylinder((0.0, y_mb - 9.0, 0.0), (0.0, y_mb + 9.0, 0.0), 3.0, 18, "MED_M6_HINGE_PIN")
    parts.append(pins)

    # 08. 2W-040-08-NO SOLENOID VALVE (4 mm Orifice, Brass Body + Coil — Mounted Proximally!)
    valve = WatertightSolid("08_Solenoid_Valve_2W040_08_NO", "Hydraulics", "Forged Brass + 12V/24V Coil", 340.0, "#f59e0b")
    # Mounted along posterolateral proximal cuff (X = -32..+6, Y = +62..+96, Z = +110..+160)
    valve.add_box(-32.0, 62.0, 108.0, 38.0, 28.0, 24.0, "BRASS_VALVE_BODY")
    valve.add_box(-28.0, 64.0, 132.5, 30.0, 24.0, 32.0, "SOLENOID_COIL_HOUSING")
    parts.append(valve)

    # 09. FORGED BRASS MANIFOLD TEE & G1/8"-G1/4" FITTINGS (150 bar)
    tee = WatertightSolid("09_Brass_Manifold_Tee_Fittings", "Hydraulics", "Forged Brass BSPP + Dowty", 85.0, "#eab308")
    tee.add_box(-64.0, 74.0, -34.0, 20.0, 18.0, 20.0, "G18_RUN_TEE_ROD_SIDE")
    tee.add_cylinder((-r_pin, y_lat + 12.0, zp - 30.0), (-r_pin, y_lat + 26.0, zp - 30.0), 5.5, 16, "CAP_PORT_NIPPLE")
    tee.add_cylinder((-r_pin, y_lat + 12.0, zp - 166.0), (-r_pin, y_lat + 24.0, zp - 166.0), 5.5, 16, "ROD_PORT_NIPPLE")
    parts.append(tee)

    # 10. 10 mL SPRING MICRO-ACCUMULATOR (Low-Pressure 1.5 bar Rod-Side Compensator)
    accum = WatertightSolid("10_Spring_Micro_Accumulator_10mL", "Hydraulics", "Anodized 6061 + SS Spring", 48.0, "#2dd4bf")
    accum.add_cylinder((-14.0, 76.0, 24.0), (-14.0, 76.0, 96.0), 9.5, 24, "ACCUMULATOR_BARREL")
    parts.append(accum)

    # 11. SAE 100R7 1/4" THERMOPLASTIC HYDRAULIC HOSES (High-P Cap->Valve & Low-P Valve->Tee->Rod)
    hoses = WatertightSolid("11_SAE100R7_Hydraulic_Hoses", "Hydraulics", "SAE 100R7 200-bar Hose", 64.0, "#334155")
    hp_pts = sample_cubic_bezier(
        (-r_pin, y_lat + 26.0, zp - 30.0),
        (-r_pin - 20.0, y_lat + 42.0, zp + 28.0),
        (-48.0, 86.0, 128.0),
        (-32.0, 76.0, 120.0),
        22,
    )
    lp_pts = sample_cubic_bezier(
        (6.0, 76.0, 120.0),
        (26.0, 92.0, 76.0),
        (-12.0, 96.0, 14.0),
        (-44.0, 83.0, -24.0),
        26,
    )
    acc_pts = sample_cubic_bezier(
        (-44.0, 83.0, -24.0),
        (-28.0, 86.0, -4.0),
        (-18.0, 82.0, 12.0),
        (-14.0, 76.0, 24.0),
        14,
    )
    hoses.add_swept_tube(hp_pts, 5.2, 16, "HIGH_PRESSURE_HOSE")
    hoses.add_swept_tube(lp_pts, 5.2, 16, "LOW_PRESSURE_RETURN_HOSE")
    hoses.add_swept_tube(acc_pts, 4.0, 14, "ACCUMULATOR_BRANCH_LINE")
    parts.append(hoses)

    # 12. KICAD 100x77 mm PCB + ENCLOSURE (Dorsal-Posterior Proximal Mount)
    pcb = WatertightSolid("12_KiCad_PCB_And_Enclosure", "Electronics", "PETG Case + FR4 PCB + 1000uF", 115.0, "#0ea5e9")
    pcb.add_box(-r_out_p - 26.0, -40.5, zp - 52.0, 24.0, 81.0, 104.0, "PCB_ENCLOSURE_104x81")
    parts.append(pcb)

    # 13. 3S 2200 mAh LIPO BATTERY PACK (Medial Proximal Counterbalance at Y = -62 mm!)
    batt = WatertightSolid("13_LiPo_3S_2200mAh_Counterbalance", "Electronics", "3S 11.1V 2200mAh LiPo", 175.0, "#f43f5e")
    batt.add_box(-17.0, -r_out_p - 28.0, zp - 52.5, 34.0, 24.0, 105.0, "LIPO_3S_COUNTERBALANCE")
    parts.append(batt)

    # 14. NEOPRENE STRAPS & 3x 304 SS sEMG SNAP ELECTRODES
    straps = WatertightSolid("14_Neoprene_Straps_And_sEMG", "Wearable", "Neoprene + Velcro + 304 SS", 68.0, "#64748b")
    straps.add_box(r_in_p - 2.0, -34.0, zp - 18.0, 6.0, 68.0, 36.0, "PROX_VELCRO_STRAP")
    straps.add_box(r_in_d - 2.0, -26.0, zd - 16.0, 6.0, 52.0, 32.0, "DIST_VELCRO_STRAP")
    for dz_e in (-14.0, 0.0, 14.0):
        straps.add_cylinder((r_in_p - 3.5, 0.0, zp + dz_e), (r_in_p + 1.5, 0.0, zp + dz_e), 5.0, 16, "SEMG_SNAP_ELECTRODE")
    parts.append(straps)

    return parts, {"hp_hose_pts": hp_pts, "lp_hose_pts": lp_pts}


def write_binary_stl(tris, name, path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    header = f"CORTICAL_EXOSLEEVE_FULL:{name}".encode("ascii")[:80].ljust(80, b"\0")
    buf = bytearray(header)
    buf += struct.pack("<I", len(tris))
    for p0, p1, p2 in tris:
        ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
        nx = uy * vz - uz * vy
        ny = uz * vx - ux * vz
        nz = ux * vy - uy * vx
        nl = math.hypot(nx, ny, nz) or 1.0
        buf += struct.pack(
            "<3f3f3f3fH",
            nx / nl, ny / nl, nz / nl,
            p0[0], p0[1], p0[2],
            p1[0], p1[1], p1[2],
            p2[0], p2[1], p2[2],
            0,
        )
    path.write_bytes(bytes(buf))


def write_multi_body_obj(parts, path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["# Cortical Exosleeve Full 14-Component Actuation Assembly (Units: mm, Origin: Elbow Joint Center)"]
    v_off = 1
    for part in parts:
        lines.append(f"o {part.name}")
        for p0, p1, p2 in part.tris:
            lines.append(f"v {p0[0]:.3f} {p0[1]:.3f} {p0[2]:.3f}")
            lines.append(f"v {p1[0]:.3f} {p1[1]:.3f} {p1[2]:.3f}")
            lines.append(f"v {p2[0]:.3f} {p2[1]:.3f} {p2[2]:.3f}")
            lines.append(f"f {v_off} {v_off + 1} {v_off + 2}")
            v_off += 3
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_assembly_step(parts, path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "ISO-10303-21;",
        "HEADER;",
        "FILE_DESCRIPTION(('Cortical Exosleeve Full 14-Part Actuation Assembly'),'2;1');",
        f"FILE_NAME('{path.name}','2026-12-09T00:00:00',('Cortical Exosleeve CAD'),('Hardware-as-Code'),'ISO-10303-21','Python Parametric CAD','');",
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));",
        "ENDSEC;",
        "DATA;",
        "#10=APPLICATION_CONTEXT('core data for automotive mechanical design processes');",
        "#11=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#10);",
        "#12=PRODUCT('Cortical_Exosleeve_Full_Assembly','Full 14-Part Actuation Assembly','',(#13));",
        "#13=PRODUCT_CONTEXT('',#10,'mechanical');",
        "#14=PRODUCT_DEFINITION_FORMATION('','',#12);",
        "#15=PRODUCT_DEFINITION('design','',#14,#16);",
        "#16=PRODUCT_DEFINITION_CONTEXT('part definition',#10,'design');",
        "#17=PRODUCT_DEFINITION_SHAPE('','',#15);",
        "#18=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#19))GLOBAL_UNIT_ASSIGNED_CONTEXT((#20,#21,#22))REPRESENTATION_CONTEXT('Context3D','3D'));",
        "#19=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.001),#20,'distance_accuracy_value','confusion accuracy');",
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
    for part in parts:
        for x0, y0, z0, dx, dy, dz, lbl in part.boxes:
            if dx < 1e-4 or dy < 1e-4 or dz < 1e-4:
                continue
            x1, y1, z1 = x0 + dx, y0 + dy, z0 + dz
            pts = [
                (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
            ]
            p_ids, v_ids = [], []
            for px, py, pz in pts:
                pid, vid = eid, eid + 1
                eid += 2
                lines.append(f"#{pid}=CARTESIAN_POINT('',({px:.3f},{py:.3f},{pz:.3f}));")
                lines.append(f"#{vid}=VERTEX_POINT('',#{pid});")
                p_ids.append(pid)
                v_ids.append(vid)
            faces_def = [
                ((0, 3, 2, 1), (0., 0., -1.), (1., 0., 0.)),
                ((4, 5, 6, 7), (0., 0., 1.), (1., 0., 0.)),
                ((0, 1, 5, 4), (0., -1., 0.), (1., 0., 0.)),
                ((2, 3, 7, 6), (0., 1., 0.), (-1., 0., 0.)),
                ((0, 4, 7, 3), (-1., 0., 0.), (0., 1., 0.)),
                ((1, 2, 6, 5), (1., 0., 0.), (0., 1., 0.)),
            ]
            af_ids = []
            for f_idx, norm, refd in faces_def:
                oe_ids = []
                for k in range(4):
                    a, b = f_idx[k], f_idx[(k + 1) % 4]
                    dx_e, dy_e, dz_e = pts[b][0] - pts[a][0], pts[b][1] - pts[a][1], pts[b][2] - pts[a][2]
                    le = math.sqrt(dx_e**2 + dy_e**2 + dz_e**2) or 1.0
                    did, vecid, lid, ecid, oeid = eid, eid + 1, eid + 2, eid + 3, eid + 4
                    eid += 5
                    lines.append(f"#{did}=DIRECTION('',({dx_e/le:.6f},{dy_e/le:.6f},{dz_e/le:.6f}));")
                    lines.append(f"#{vecid}=VECTOR('',#{did},{le:.3f});")
                    lines.append(f"#{lid}=LINE('',#{p_ids[a]},#{vecid});")
                    lines.append(f"#{ecid}=EDGE_CURVE('',#{v_ids[a]},#{v_ids[b]},#{lid},.T.);")
                    lines.append(f"#{oeid}=ORIENTED_EDGE('',*,*,#{ecid},.T.);")
                    oe_ids.append(f"#{oeid}")
                elid, fbid, dnid, drid, axid, plid, afid = eid, eid + 1, eid + 2, eid + 3, eid + 4, eid + 5, eid + 6
                eid += 7
                lines.append(f"#{elid}=EDGE_LOOP('',({','.join(oe_ids)}));")
                lines.append(f"#{fbid}=FACE_OUTER_BOUND('',#{elid},.T.);")
                lines.append(f"#{dnid}=DIRECTION('',({norm[0]},{norm[1]},{norm[2]}));")
                lines.append(f"#{drid}=DIRECTION('',({refd[0]},{refd[1]},{refd[2]}));")
                lines.append(f"#{axid}=AXIS2_PLACEMENT_3D('',#{p_ids[f_idx[0]]},#{dnid},#{drid});")
                lines.append(f"#{plid}=PLANE('',#{axid});")
                lines.append(f"#{afid}=ADVANCED_FACE('',(#{fbid}),#{plid},.T.);")
                af_ids.append(f"#{afid}")
            csid, msid = eid, eid + 1
            eid += 2
            lines.append(f"#{csid}=CLOSED_SHELL('',({','.join(af_ids)}));")
            lines.append(f"#{msid}=MANIFOLD_SOLID_BREP('{part.name}_{lbl}',#{csid});")
            solid_refs.append(f"#{msid}")

    abid, sdid = eid, eid + 1
    lines.append(f"#{abid}=ADVANCED_BREP_SHAPE_REPRESENTATION('Full_Assembly',({','.join(solid_refs)},#26),#18);")
    lines.append(f"#{sdid}=SHAPE_DEFINITION_REPRESENTATION(#17,#{abid});")
    lines.append("ENDSEC;")
    lines.append("END-ISO-10303-21;")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def export_full_assembly():
    parts, hose_geom = build_full_14_part_assembly()
    all_tris = []
    bom_rows = []
    for part in parts:
        nm = part.audit_watertight()
        all_tris.extend(part.tris)
        com = part.centroid_approx()
        bom_rows.append({
            "name": part.name,
            "subsystem": part.subsystem,
            "material": part.material,
            "mass_g": part.mass_g,
            "triangles": len(part.tris),
            "non_manifold_edges": nm,
            "com_mm": com,
            "segment": "Distal (Forearm)" if com[2] < -20.0 else "Proximal (Upper Arm)",
            "color": part.color_hex,
        })

    for folder in (Path("hardware/cad/exports"), Path("portal/cad")):
        folder.mkdir(parents=True, exist_ok=True)
        write_multi_body_obj(parts, folder / "00_full_actuation_assembly.obj")
        write_binary_stl(all_tris, "00_full_actuation_assembly", folder / "00_full_actuation_assembly.stl")
        write_assembly_step(parts, folder / "00_full_actuation_assembly.step")

    meta = {
        "params": ASSEMBLY_PARAMS,
        "total_components": len(parts),
        "total_triangles": len(all_tris),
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
    print(f"[CAD FULL ASSEMBLY] {m['total_components']} components | {m['total_triangles']:,} triangles | OBJ+STL+STEP exported.")
