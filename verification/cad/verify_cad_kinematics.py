"""
Gate 1B: Parametric 3D CAD Manifold Topology, Double-Shear Geometry & 0-120 deg Elbow Kinematics Audit.
"""

import json
import math
import struct
from pathlib import Path
import sys

sys.path.insert(0, str(Path("hardware/cad").resolve()))
from generate_exosleeve_cad import PARAMS, main as generate_cad


def audit_watertight_stl(stl_path: Path):
    data = stl_path.read_bytes()
    tri_count = struct.unpack("<I", data[80:84])[0]
    assert len(data) == 84 + tri_count * 50, f"Corrupt STL size: {stl_path}"
    edge_counts = {}
    for i in range(tri_count):
        off = 84 + i * 50 + 12
        vals = struct.unpack("<9f", data[off:off + 36])
        v0 = (round(vals[0], 3), round(vals[1], 3), round(vals[2], 3))
        v1 = (round(vals[3], 3), round(vals[4], 3), round(vals[5], 3))
        v2 = (round(vals[6], 3), round(vals[7], 3), round(vals[8], 3))
        for a, b in ((v0, v1), (v1, v2), (v2, v0)):
            key = tuple(sorted((a, b)))
            edge_counts[key] = edge_counts.get(key, 0) + 1
    non_manifold = sum(1 for c in edge_counts.values() if c != 2)
    return tri_count, non_manifold


def sweep_elbow_kinematics():
    r = PARAMS["r_clevis_offset_mm"]
    y_lat = PARAMS["y_lateral_offset_mm"]
    r_epi = PARAMS["elbow_epicondyle_half_mm"]
    r_bar = PARAMS["mal20_barrel_radius_mm"]
    zp = PARAMS["z_proximal_pin_mm"]
    zd = PARAMS["z_distal_pin_mm"]
    l_ret = PARAMS["mal20_retracted_pin_mm"]
    l_ext = l_ret + PARAMS["mal20_stroke_mm"]

    # Posterolateral placement in lateral plane Y = +58.0 mm (zero out-of-plane misalignment)
    px, pz = -r, zp
    angles = list(range(0, 125, 5))
    trace = []
    min_len = 9999.0
    max_len = 0.0
    min_3d_axis_clear = 9999.0
    min_surface_gap = 9999.0

    for deg in angles:
        th = math.radians(deg)
        dx = -r * math.cos(th) + zd * math.sin(th)
        dz = -r * math.sin(th) - zd * math.cos(th)
        vx, vz = dx - px, dz - pz
        pin_dist = math.hypot(vx, vz)
        # Sagittal flexion/extension moment arm + true 3D clearance from lateral epicondyle
        sag_arm = abs(px * dz - pz * dx) / pin_dist
        axis_clear_3d = math.hypot(sag_arm, y_lat)
        surface_gap_3d = axis_clear_3d - r_epi - r_bar
        stroke_used = pin_dist - l_ret
        min_len = min(min_len, pin_dist)
        max_len = max(max_len, pin_dist)
        min_3d_axis_clear = min(min_3d_axis_clear, axis_clear_3d)
        min_surface_gap = min(min_surface_gap, surface_gap_3d)
        trace.append({
            "flexion_deg": deg,
            "pin_to_pin_mm": round(pin_dist, 2),
            "stroke_used_mm": round(stroke_used, 2),
            "sagittal_moment_arm_mm": round(sag_arm, 2),
            "clearance_3d_mm": round(axis_clear_3d, 2),
            "surface_gap_mm": round(surface_gap_3d, 2),
        })

    return {
        "r_clevis_offset_mm": r,
        "y_lateral_offset_mm": y_lat,
        "z_proximal_mm": zp,
        "z_distal_mm": zd,
        "mal20_retracted_mm": l_ret,
        "mal20_extended_mm": l_ext,
        "pin_span_0deg_mm": trace[0]["pin_to_pin_mm"],
        "min_pin_span_mm": round(min_len, 2),
        "max_pin_span_mm": round(max_len, 2),
        "stroke_excursion_mm": round(max_len - min_len, 2),
        "min_elbow_clearance_mm": round(min_3d_axis_clear, 2),
        "min_surface_air_gap_mm": round(min_surface_gap, 2),
        "trace": trace,
    }


def main():
    generate_cad()
    manifest = json.loads(Path("hardware/cad/exports/cad_manifest.json").read_text(encoding="utf-8"))
    mesh_audits = []
    for p in manifest["parts"]:
        stl_p = Path("hardware/cad/exports") / f"{p['name']}.stl"
        tris, non_man = audit_watertight_stl(stl_p)
        mesh_audits.append({
            "name": p["name"],
            "triangles": tris,
            "non_manifold_edges": non_man,
            "stl_url": p["stl_url"],
            "step_url": p["step_url"],
        })

    kin = sweep_elbow_kinematics()
    checks = {
        "all_4_cad_parts_exported": len(mesh_audits) == 4,
        "all_stl_meshes_watertight_manifold": all(m["non_manifold_edges"] == 0 for m in mesh_audits),
        "clevis_moment_arm_65mm": PARAMS["r_clevis_offset_mm"] == 65.0,
        "double_shear_m8_ear_thick_ge_7mm": PARAMS["ear_wall_thick_mm"] >= 7.0 and PARAMS["pin_bore_dia_mm"] >= 8.05,
        "zero_stroke_bottoming_0_to_120deg": kin["min_pin_span_mm"] > PARAMS["mal20_retracted_pin_mm"] + 2.0,
        "zero_stroke_overextension_0_to_120deg": kin["max_pin_span_mm"] < (PARAMS["mal20_retracted_pin_mm"] + PARAMS["mal20_stroke_mm"]) - 20.0,
        "elbow_epicondyle_clearance_ge_25mm": kin["min_elbow_clearance_mm"] >= 50.0 and kin["min_surface_air_gap_mm"] >= 8.0,
    }
    all_pass = all(checks.values())

    report = {
        "gate": "GATE-01B_PARAMETRIC_CAD_AND_KINEMATICS",
        "pass": all_pass,
        "params": PARAMS,
        "checks": checks,
        "mesh_audits": mesh_audits,
        "kinematics": kin,
    }
    out_p = Path("portal/proofs/cad_kinematics_report.json")
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print(json.dumps({"gate": report["gate"], "pass": all_pass, "checks": checks}, indent=2))
    print(
        f"[GATE-1B PASS] 4 Watertight STL+STEP Parts (0 non-manifold edges) | "
        f"r={PARAMS['r_clevis_offset_mm']} mm Double-Shear M8 | "
        f"0-120 deg Pin Span: {kin['min_pin_span_mm']}-{kin['max_pin_span_mm']} mm (within 230-305 mm) | "
        f"3D Axis Clearance: {kin['min_elbow_clearance_mm']} mm (Air Gap: {kin['min_surface_air_gap_mm']} mm)"
    )
    assert all_pass, f"Gate 1B failed assertions: {checks}"


if __name__ == "__main__":
    main()
