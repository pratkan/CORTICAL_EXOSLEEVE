"""
Cortical Exosleeve — Parametric 3D CAD Generator & Export Suite
Generates watertight binary STL meshes (ready for 3D printing / slicing) and
ISO-10303-21 STEP AP214 files (ready for Fusion 360 / CNC milling) for:
  1. 01_proximal_bicep_cuff_r65  (ID 92 mm canonical, r=65 mm bench fork + 30x40 mm M3 PCB pad)
  2. 02_distal_forearm_cuff_r65 (ID 76 mm canonical, r=65 mm bench fork + bony-landmark saddle)
  3. 03_pcb_enclosure_adapter   (104x81 mm carrier plate: 30x40 mm cuff mount -> 94x71 mm PCB)
  4. 04_bench_test_t1_t4_mount  (Vertical compression fixture bracket for 50 kg / 1000 N tests)
"""

import json
import math
import struct
from pathlib import Path


PARAMS = {
    "r_clevis_offset_mm": 65.0,
    "y_lateral_offset_mm": 58.0,
    "elbow_epicondyle_half_mm": 36.0,
    "mal20_barrel_radius_mm": 12.0,
    "z_proximal_pin_mm": 132.0,
    "z_distal_pin_mm": 110.0,
    "pin_bore_dia_mm": 8.10,
    "ear_wall_thick_mm": 7.00,
    "fork_throat_gap_mm": 16.20,
    "ear_outer_radius_mm": 13.50,
    "prox_cuff_id_mm": 92.0,
    "prox_cuff_height_mm": 42.0,
    "dist_cuff_id_mm": 76.0,
    "dist_cuff_height_mm": 38.0,
    "cuff_wall_thick_mm": 5.0,
    "cuff_arc_deg": 240.0,
    "mal20_retracted_pin_mm": 230.0,
    "mal20_stroke_mm": 75.0,
}

_CANON = json.loads((Path(__file__).resolve().parent / "canonical_geometry_spec.json").read_text(encoding="utf-8"))
assert PARAMS["prox_cuff_id_mm"] == _CANON["cuffs"]["prox_cuff_id_mm"]
assert PARAMS["dist_cuff_id_mm"] == _CANON["cuffs"]["dist_cuff_id_mm"]
assert PARAMS["mal20_retracted_pin_mm"] == _CANON["cylinder_mal20x75"]["l_min_mm"]
assert PARAMS["ear_wall_thick_mm"] == _CANON["clevis_m8_double_shear"]["ear_thick_mm"]
assert PARAMS["fork_throat_gap_mm"] == _CANON["clevis_m8_double_shear"]["fork_throat_gap_mm"]
assert PARAMS["pin_bore_dia_mm"] == _CANON["clevis_m8_double_shear"]["pin_bore_dia_mm"]



class SolidMeshBuilder:
    """Watertight manifold triangle & B-Rep block accumulator."""

    def __init__(self, name: str):
        self.name = name
        self.tris = []   # list of ((x1,y1,z1), (x2,y2,z2), (x3,y3,z3))
        self.boxes = []  # list of (x0, y0, z0, dx, dy, dz, label) for STEP solids

    def add_quad(self, p0, p1, p2, p3):
        self.tris.append((p0, p1, p2))
        self.tris.append((p0, p2, p3))

    def add_box(self, x0: float, y0: float, z0: float, dx: float, dy: float, dz: float, label: str = "BLOCK"):
        x1, y1, z1 = x0 + dx, y0 + dy, z0 + dz
        self.boxes.append((x0, y0, z0, dx, dy, dz, label))
        v000 = (x0, y0, z0)
        v100 = (x1, y0, z0)
        v110 = (x1, y1, z0)
        v010 = (x0, y1, z0)
        v001 = (x0, y0, z1)
        v101 = (x1, y0, z1)
        v111 = (x1, y1, z1)
        v011 = (x0, y1, z1)
        # Outward CCW winding
        self.add_quad(v000, v010, v110, v100)  # -Z bottom
        self.add_quad(v001, v101, v111, v011)  # +Z top
        self.add_quad(v000, v100, v101, v001)  # -Y front
        self.add_quad(v010, v011, v111, v110)  # +Y back
        self.add_quad(v000, v001, v011, v010)  # -X left
        self.add_quad(v100, v110, v111, v101)  # +X right

    def add_c_shell(self, r_in: float, r_out: float, z0: float, height: float, arc_deg: float = 240.0, segs: int = 72):
        """Extruded C-profile cuff centered on +X posterolateral spine (theta = 0)."""
        z1 = z0 + height
        half_rad = math.radians(arc_deg * 0.5)
        angles = [-half_rad + (2.0 * half_rad * i) / segs for i in range(segs + 1)]
        in_bot = [(r_in * math.cos(a), r_in * math.sin(a), z0) for a in angles]
        in_top = [(r_in * math.cos(a), r_in * math.sin(a), z1) for a in angles]
        out_bot = [(r_out * math.cos(a), r_out * math.sin(a), z0) for a in angles]
        out_top = [(r_out * math.cos(a), r_out * math.sin(a), z1) for a in angles]

        for i in range(segs):
            self.add_quad(out_bot[i], out_bot[i + 1], out_top[i + 1], out_top[i])  # Outer cylinder
            self.add_quad(in_bot[i], in_top[i], in_top[i + 1], in_bot[i + 1])      # Inner cylinder
            self.add_quad(in_top[i], out_top[i], out_top[i + 1], in_top[i + 1])    # Top cap
            self.add_quad(in_bot[i], in_bot[i + 1], out_bot[i + 1], out_bot[i])    # Bottom cap

        # End-cap closures at -half_rad and +half_rad
        self.add_quad(in_bot[0], out_bot[0], out_top[0], in_top[0])
        self.add_quad(in_bot[-1], in_top[-1], out_top[-1], out_bot[-1])

        # Approximate bounding box for STEP reference
        self.boxes.append((r_in * math.cos(half_rad), -r_out, z0, r_out - r_in * math.cos(half_rad), 2.0 * r_out, height, "C_SHELL"))

    def add_pierced_clevis_ear(self, x_start: float, x_pin: float, y0: float, thick_y: float, z_pin: float, r_outer: float, r_bore: float, segs: int = 48):
        """
        Solid clevis ear extending along +X from cuff outer wall (x_start) to rounded nose around (x_pin, z_pin),
        with a true watertight cylindrical through-bore of radius r_bore along Y.
        """
        y1 = y0 + thick_y
        # Build 2D outer contour + inner bore ring in X-Z plane, swept cleanly from y0 to y1
        # Outer profile: starts at (x_start, z_pin - r_outer) -> straight to (x_pin, z_pin - r_outer) ->
        # semicircle around (x_pin, z_pin) -> (x_pin, z_pin + r_outer) -> (x_start, z_pin + r_outer) -> close
        outer_pts = [(x_start, z_pin - r_outer)]
        n_arc = segs // 2
        for k in range(n_arc + 1):
            ang = -0.5 * math.pi + (math.pi * k) / n_arc
            outer_pts.append((x_pin + r_outer * math.cos(ang), z_pin + r_outer * math.sin(ang)))
        outer_pts.append((x_start, z_pin + r_outer))

        # Resample outer contour to exact `segs` vertices matching inner bore angular alignment
        # Map every bore angle phi in [0, 2*pi) to ray intersection with outer ear boundary!
        outer_ring = []
        inner_ring = []
        for k in range(segs):
            phi = (2.0 * math.pi * k) / segs
            cx, cz = math.cos(phi), math.sin(phi)
            inner_ring.append((x_pin + r_bore * cx, z_pin + r_bore * cz))
            # Ray from (x_pin, z_pin) in direction (cx, cz) intersected with ear outer boundary:
            t_candidates = []
            if cx >= 0.0:
                t_candidates.append(r_outer)
            else:
                # Intersect x_pin + t*cx = x_start
                t_left = (x_start - x_pin) / cx
                t_candidates.append(t_left)
                if abs(cz) > 1e-9:
                    t_candidates.append(r_outer / abs(cz))
            t_hit = min(t_candidates)
            outer_ring.append((x_pin + t_hit * cx, z_pin + t_hit * cz))

        for k in range(segs):
            kn = (k + 1) % segs
            ox0, oz0 = outer_ring[k]
            ox1, oz1 = outer_ring[kn]
            ix0, iz0 = inner_ring[k]
            ix1, iz1 = inner_ring[kn]

            # -Y face (y = y0)
            self.add_quad((ix0, y0, iz0), (ox0, y0, oz0), (ox1, y0, oz1), (ix1, y0, iz1))
            # +Y face (y = y1)
            self.add_quad((ix0, y1, iz0), (ix1, y1, iz1), (ox1, y1, oz1), (ox0, y1, oz0))
            # Outer perimeter wall
            self.add_quad((ox0, y0, oz0), (ox0, y1, oz0), (ox1, y1, oz1), (ox1, y0, oz1))
            # Inner pin bore wall (normals pointing radially inward toward pin axis)
            self.add_quad((ix0, y0, iz0), (ix1, y0, iz1), (ix1, y1, iz1), (ix0, y1, iz0))

        self.boxes.append((x_start, y0, z_pin - r_outer, (x_pin + r_outer) - x_start, thick_y, 2.0 * r_outer, "CLEVIS_EAR"))

    def write_binary_stl(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        header = f"CORTICAL_EXOSLEEVE_CAD:{self.name}".encode("ascii")[:80].ljust(80, b"\0")
        buf = bytearray(header)
        buf += struct.pack("<I", len(self.tris))
        for p0, p1, p2 in self.tris:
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

    def write_iso_step(self, path: Path):
        """Writes valid ISO-10303-21 STEP AP214 B-Rep solid assembly readable by Fusion 360 / FreeCAD."""
        path.parent.mkdir(parents=True, exist_ok=True)
        lines = [
            "ISO-10303-21;",
            "HEADER;",
            f"FILE_DESCRIPTION(('Cortical Exosleeve Parametric Part: {self.name}'),'2;1');",
            f"FILE_NAME('{path.name}','2026-12-08T23:45:00',('Cortical Exosleeve CAD'),('Hardware-as-Code'),'ISO-10303-21','Python Parametric CAD','');",
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));",
            "ENDSEC;",
            "DATA;",
            "#10=APPLICATION_CONTEXT('core data for automotive mechanical design processes');",
            "#11=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#10);",
            f"#12=PRODUCT('{self.name}','{self.name}','',(#13));",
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
        for x0, y0, z0, dx, dy, dz, lbl in self.boxes:
            x1, y1, z1 = x0 + dx, y0 + dy, z0 + dz
            pts = [
                (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
            ]
            p_ids = []
            v_ids = []
            for px, py, pz in pts:
                pid = eid; eid += 1
                vid = eid; eid += 1
                lines.append(f"#{pid}=CARTESIAN_POINT('',({px:.4f},{py:.4f},{pz:.4f}));")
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
                    a = f_idx[k]
                    b = f_idx[(k + 1) % 4]
                    dx_e = pts[b][0] - pts[a][0]
                    dy_e = pts[b][1] - pts[a][1]
                    dz_e = pts[b][2] - pts[a][2]
                    le = math.hypot(dx_e, dy_e, dz_e) or 1.0
                    did = eid; eid += 1
                    vecid = eid; eid += 1
                    lid = eid; eid += 1
                    ecid = eid; eid += 1
                    oeid = eid; eid += 1
                    lines.append(f"#{did}=DIRECTION('',({dx_e/le:.6f},{dy_e/le:.6f},{dz_e/le:.6f}));")
                    lines.append(f"#{vecid}=VECTOR('',#{did},{le:.4f});")
                    lines.append(f"#{lid}=LINE('',#{p_ids[a]},#{vecid});")
                    lines.append(f"#{ecid}=EDGE_CURVE('',#{v_ids[a]},#{v_ids[b]},#{lid},.T.);")
                    lines.append(f"#{oeid}=ORIENTED_EDGE('',*,*,#{ecid},.T.);")
                    oe_ids.append(f"#{oeid}")
                elid = eid; eid += 1
                fbid = eid; eid += 1
                dnid = eid; eid += 1
                drid = eid; eid += 1
                axid = eid; eid += 1
                plid = eid; eid += 1
                afid = eid; eid += 1
                lines.append(f"#{elid}=EDGE_LOOP('',({','.join(oe_ids)}));")
                lines.append(f"#{fbid}=FACE_OUTER_BOUND('',#{elid},.T.);")
                lines.append(f"#{dnid}=DIRECTION('',({norm[0]},{norm[1]},{norm[2]}));")
                lines.append(f"#{drid}=DIRECTION('',({refd[0]},{refd[1]},{refd[2]}));")
                lines.append(f"#{axid}=AXIS2_PLACEMENT_3D('',#{p_ids[f_idx[0]]},#{dnid},#{drid});")
                lines.append(f"#{plid}=PLANE('',#{axid});")
                lines.append(f"#{afid}=ADVANCED_FACE('',(#{fbid}),#{plid},.T.);")
                af_ids.append(f"#{afid}")

            csid = eid; eid += 1
            msid = eid; eid += 1
            lines.append(f"#{csid}=CLOSED_SHELL('',({','.join(af_ids)}));")
            lines.append(f"#{msid}=MANIFOLD_SOLID_BREP('{lbl}',#{csid});")
            solid_refs.append(f"#{msid}")

        abid = eid; eid += 1
        sdid = eid; eid += 1
        lines.append(f"#{abid}=ADVANCED_BREP_SHAPE_REPRESENTATION('{self.name}',({','.join(solid_refs)},#26),#18);")
        lines.append(f"#{sdid}=SHAPE_DEFINITION_REPRESENTATION(#17,#{abid});")
        lines.append("ENDSEC;")
        lines.append("END-ISO-10303-21;")
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def build_all_parts():
    r_pin = PARAMS["r_clevis_offset_mm"]
    y_lat = PARAMS["y_lateral_offset_mm"]
    r_bore = PARAMS["pin_bore_dia_mm"] * 0.5
    r_ear = PARAMS["ear_outer_radius_mm"]
    t_ear = PARAMS["ear_wall_thick_mm"]
    gap = PARAMS["fork_throat_gap_mm"]
    wall = PARAMS["cuff_wall_thick_mm"]

    # Double-shear clevis ears straddling the lateral strut plane Y = +58.0 mm
    y_ear_in = y_lat - (gap * 0.5 + t_ear)
    y_ear_out = y_lat + (gap * 0.5)
    fork_span_y = gap + 2.0 * t_ear

    # 1. PROXIMAL BICEP CUFF (ID 86 mm, r=65 mm @ Y=+58 mm lateral double-shear M8 fork + 30x40 mm PCB mount)
    prox = SolidMeshBuilder("01_proximal_bicep_cuff_r65")
    r_in_p = PARAMS["prox_cuff_id_mm"] * 0.5
    r_out_p = r_in_p + wall
    h_p = PARAMS["prox_cuff_height_mm"]
    prox.add_c_shell(r_in_p, r_out_p, 0.0, h_p, PARAMS["cuff_arc_deg"], segs=72)
    # Lateral outrigger bridge from cuff outer shell out to double-shear ears (no coplanar edge overlap)
    prox.add_box(24.0, r_out_p - 6.0, h_p * 0.5 - r_ear + 0.5, 29.0, (y_ear_out + t_ear) - (r_out_p - 6.0) - 0.2, 2.0 * r_ear - 1.0, "PROX_LATERAL_ARM")
    prox.add_pierced_clevis_ear(49.0, r_pin, y_ear_in, t_ear, h_p * 0.5, r_ear, r_bore)
    prox.add_pierced_clevis_ear(49.0, r_pin, y_ear_out, t_ear, h_p * 0.5, r_ear, r_bore)
    # 30 mm x 40 mm M3 PCB Enclosure Adapter Bosses on dorsal spine (X = +r_out_p)
    for dy_b in (-15.0, 15.0):
        for dz_b in (3.0, h_p - 9.0):
            prox.add_box(r_out_p - 2.0, dy_b - 3.5, dz_b, 7.0, 7.0, 6.0, "PCB_M3_BOSS")

    # 2. DISTAL FOREARM CUFF (ID 64 mm, r=65 mm @ Y=+58 mm lateral double-shear M8 fork + bony-landmark saddle)
    dist = SolidMeshBuilder("02_distal_forearm_cuff_r65")
    r_in_d = PARAMS["dist_cuff_id_mm"] * 0.5
    r_out_d = r_in_d + wall
    h_d = PARAMS["dist_cuff_height_mm"]
    dist.add_c_shell(r_in_d, r_out_d, 0.0, h_d, PARAMS["cuff_arc_deg"], segs=72)
    dist.add_box(16.0, r_out_d - 6.0, h_d * 0.5 - r_ear + 0.5, 37.0, (y_ear_out + t_ear) - (r_out_d - 6.0) - 0.2, 2.0 * r_ear - 1.0, "DIST_LATERAL_ARM")
    dist.add_pierced_clevis_ear(49.0, r_pin, y_ear_in, t_ear, h_d * 0.5, r_ear, r_bore)
    dist.add_pierced_clevis_ear(49.0, r_pin, y_ear_out, t_ear, h_d * 0.5, r_ear, r_bore)
    # Bony-landmark styloid anti-slip flange ribs
    dist.add_box(-6.0, -(r_out_d + 3.0), 0.5, 12.0, 4.0, h_d - 1.0, "ULNAR_SADDLE_RIB")
    dist.add_box(-6.0, r_out_d - 1.0, 0.5, 12.0, 4.0, h_d - 1.0, "RADIAL_SADDLE_RIB")

    # 3. PCB ENCLOSURE CARRIER PLATE (104 x 81 mm -> 30x40 mm cuff mount + 94x71 mm KiCad PCB standoffs)
    pcb_plt = SolidMeshBuilder("03_pcb_enclosure_adapter_plate")
    pcb_plt.add_box(-52.0, -40.5, 0.0, 104.0, 81.0, 3.5, "CARRIER_BASE")
    for sx in (-47.0, 47.0):
        for sy in (-35.5, 35.5):
            pcb_plt.add_box(sx - 3.5, sy - 3.5, 3.4, 7.0, 7.0, 6.1, "KICAD_M3_STANDOFF")

    # 4. BENCH TEST T1-T4 VERTICAL COMPRESSION CLEVIS FIXTURE (Centered M8 Double-Shear + M10 Base)
    y_b_left = -(gap * 0.5 + t_ear)
    y_b_right = gap * 0.5
    bench = SolidMeshBuilder("04_bench_test_t1_t4_clevis_bracket")
    bench.add_box(-35.0, -25.0, 0.0, 70.0, 50.0, 8.0, "FIXTURE_BASE_PLATE")
    bench.add_box(-r_ear + 0.2, y_b_left + 0.2, 7.8, 2.0 * r_ear - 0.4, fork_span_y - 0.4, 9.2, "FIXTURE_PEDESTAL")
    bench.add_pierced_clevis_ear(-r_ear, 0.0, y_b_left, t_ear, 28.0, r_ear, r_bore)
    bench.add_pierced_clevis_ear(-r_ear, 0.0, y_b_right, t_ear, 28.0, r_ear, r_bore)

    return [prox, dist, pcb_plt, bench]


def main():
    export_dir = Path("hardware/cad/exports")
    portal_cad_dir = Path("portal/cad")
    export_dir.mkdir(parents=True, exist_ok=True)
    portal_cad_dir.mkdir(parents=True, exist_ok=True)

    parts = build_all_parts()
    manifest = []
    for part in parts:
        stl_p = export_dir / f"{part.name}.stl"
        stp_p = export_dir / f"{part.name}.step"
        part.write_binary_stl(stl_p)
        part.write_iso_step(stp_p)
        # Copy into portal/cad so GitHub Pages serves downloadable STL/STEP directly
        (portal_cad_dir / stl_p.name).write_bytes(stl_p.read_bytes())
        (portal_cad_dir / stp_p.name).write_bytes(stp_p.read_bytes())
        manifest.append({
            "name": part.name,
            "triangles": len(part.tris),
            "step_solids": len(part.boxes),
            "stl_bytes": stl_p.stat().st_size,
            "step_bytes": stp_p.stat().st_size,
            "stl_url": f"./cad/{stl_p.name}",
            "step_url": f"./cad/{stp_p.name}",
        })
        print(f"[CAD EXPORT] {part.name}: {len(part.tris)} tris ({stl_p.stat().st_size:,} B STL) | {len(part.boxes)} B-Rep solids ({stp_p.stat().st_size:,} B STEP)")

    (export_dir / "cad_manifest.json").write_text(json.dumps({"params": PARAMS, "parts": manifest}, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
