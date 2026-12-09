import json
import math
import re
from pathlib import Path

PCB_PATH = Path("hardware/pcb/CORTICAL_EXOSLEEVE.kicad_pcb")
OUT_PROOF = Path("proofs/pcb_parasitics_report.json")
OUT_PORTAL = Path("portal/proofs/pcb_parasitics_report.json")

# Physical stackup constants: Standard 2-layer 1.6 mm FR-4, 1 oz copper (35 um)
CU_THICKNESS_M = 35.0e-6
RHO_CU_25C = 1.68e-8        # Ohm*m
TEMPCO_CU = 0.00393         # /C
H_SUBSTRATE_M = 1.6e-3      # 1.6 mm 2-layer FR-4 thickness
EPS_R_EFF = 3.2             # Effective microstrip permittivity on FR-4 (eps_r=4.4)
EPS_0 = 8.854187817e-12
MU_0 = 4.0e-7 * math.pi

AGGRESSOR_NETS = ["+24V", "Net-(D2-K)", "/PGND", "Net-(Q1-G)", "VALVE_PWM"]
VICTIM_NETS = ["sEMG_ANALOG", "Net-(U2-+)", "Net-(U2--)", "Net-(R9-Pad1)", "/V_REF", "/AGND"]


def parse_kicad_pcb(text: str):
    # Map net_id -> cleaned net_name
    net_map = {}
    for m in re.finditer(r'\(net\s+(\d+)\s+"([^"]*)"\)', text):
        net_map[int(m.group(1))] = m.group(2).strip()

    # Parse every routed copper segment: (segment (start x1 y1) (end x2 y2) (width w) (layer "L") (net N) ...)
    seg_pat = re.compile(
        r'\(segment\s+\(start\s+([+-]?\d*\.?\d+)\s+([+-]?\d*\.?\d+)\)\s+'
        r'\(end\s+([+-]?\d*\.?\d+)\s+([+-]?\d*\.?\d+)\)\s+'
        r'\(width\s+([+-]?\d*\.?\d+)\)\s+'
        r'\(layer\s+"([^"]+)"\)\s+'
        r'\(net\s+(\d+)\)',
        re.S,
    )
    segments = []
    for m in seg_pat.finditer(text):
        x1, y1, x2, y2, w, layer, net_id = (
            float(m.group(1)), float(m.group(2)),
            float(m.group(3)), float(m.group(4)),
            float(m.group(5)), m.group(6), int(m.group(7)),
        )
        length_mm = math.hypot(x2 - x1, y2 - y1)
        if length_mm < 1e-4:
            continue
        segments.append({
            "x1": x1, "y1": y1, "x2": x2, "y2": y2,
            "width_mm": w, "layer": layer,
            "net_id": net_id, "net_name": net_map.get(net_id, f"NET_{net_id}"),
            "length_mm": length_mm,
        })

    via_count = len(re.findall(r'\(via\s+\(at\s+', text))
    return net_map, segments, via_count


def segment_self_inductance_nh(length_mm: float, width_mm: float) -> float:
    """Rosa / Grover rectangular-conductor self-inductance (nH) for a PCB trace."""
    l_m = max(length_mm * 1e-3, 1e-6)
    w_m = max(width_mm * 1e-3, 50e-6)
    t_m = CU_THICKNESS_M
    # L = (mu0 / 2pi) * l * (ln(2*l / (w + t)) + 0.5 + 0.2235 * (w + t) / l)
    ratio = max((2.0 * l_m) / (w_m + t_m), 1.5)
    l_h = 2.0e-7 * l_m * (math.log(ratio) + 0.5 + 0.2235 * (w_m + t_m) / l_m)
    return max(l_h * 1e9, 0.05)


def segment_dc_resistance_mohm(length_mm: float, width_mm: float, temp_c: float = 25.0) -> float:
    l_m = length_mm * 1e-3
    area_m2 = max(width_mm * 1e-3, 50e-6) * CU_THICKNESS_M
    rho = RHO_CU_25C * (1.0 + TEMPCO_CU * (temp_c - 25.0))
    return (rho * l_m / area_m2) * 1e3


def min_dist_between_segments_mm(s1: dict, s2: dict) -> float:
    """Exact 2D distance between two line segments + z-layer separation if on opposite sides."""
    def pt_seg_dist(px, py, ax, ay, bx, by):
        dx, dy = bx - ax, by - ay
        denom = dx * dx + dy * dy
        if denom < 1e-12:
            return math.hypot(px - ax, py - ay)
        t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
        return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

    # Check 2D intersection
    def ccw(ax, ay, bx, by, cx, cy):
        return (cy - ay) * (bx - ax) > (by - ay) * (cx - ax)

    inter = (
        ccw(s1["x1"], s1["y1"], s2["x1"], s2["y1"], s2["x2"], s2["y2"])
        != ccw(s1["x2"], s1["y2"], s2["x1"], s2["y1"], s2["x2"], s2["y2"])
        and ccw(s1["x1"], s1["y1"], s1["x2"], s1["y2"], s2["x1"], s2["y1"])
        != ccw(s1["x1"], s1["y1"], s1["x2"], s1["y2"], s2["x2"], s2["y2"])
    )
    if inter:
        d_xy = 0.0
    else:
        d_xy = min(
            pt_seg_dist(s1["x1"], s1["y1"], s2["x1"], s2["y1"], s2["x2"], s2["y2"]),
            pt_seg_dist(s1["x2"], s1["y2"], s2["x1"], s2["y1"], s2["x2"], s2["y2"]),
            pt_seg_dist(s2["x1"], s2["y1"], s1["x1"], s1["y1"], s1["x2"], s1["y2"]),
            pt_seg_dist(s2["x2"], s2["y2"], s1["x1"], s1["y1"], s1["x2"], s1["y2"]),
        )
    dz = 0.0 if s1["layer"] == s2["layer"] else (H_SUBSTRATE_M * 1e3)
    return math.hypot(d_xy, dz)


def neumann_mutual_nh_and_cap_pf(s1: dict, s2: dict) -> tuple[float, float]:
    """Subdivided 5-point Gauss/midpoint Neumann mutual inductance (nH) + fringing mutual capacitance (pF)."""
    n_sub = 5
    dx1, dy1 = (s1["x2"] - s1["x1"]) / n_sub, (s1["y2"] - s1["y1"]) / n_sub
    dx2, dy2 = (s2["x2"] - s2["x1"]) / n_sub, (s2["y2"] - s2["y1"]) / n_sub
    dot_dir = (dx1 * dx2 + dy1 * dy2) * 1e-6  # m^2
    dz_m = 0.0 if s1["layer"] == s2["layer"] else H_SUBSTRATE_M

    dl1 = math.hypot(dx1, dy1) * 1e-3
    dl2 = math.hypot(dx2, dy2) * 1e-3
    w_avg = 0.5 * (s1["width_mm"] + s2["width_mm"]) * 1e-3

    m_h = 0.0
    c_f = 0.0
    for i in range(n_sub):
        mx1 = (s1["x1"] + (i + 0.5) * dx1) * 1e-3
        my1 = (s1["y1"] + (i + 0.5) * dy1) * 1e-3
        for j in range(n_sub):
            mx2 = (s2["x1"] + (j + 0.5) * dx2) * 1e-3
            my2 = (s2["y1"] + (j + 0.5) * dy2) * 1e-3
            r = math.sqrt((mx1 - mx2) ** 2 + (my1 - my2) ** 2 + dz_m ** 2 + (0.25 * w_avg) ** 2)
            # Neumann formula: dM = (mu0 / 4pi) * (dl1 . dl2) / r
            m_h += 1.0e-7 * (dot_dir / r)
            # Local parallel/broadside capacitive kernel weighted by proximity
            if r < 15.0e-3:
                # Microstrip/broadside coupling falls off roughly as 1 / ln(1 + 2r/w)
                c_f += (EPS_0 * EPS_R_EFF * dl1 * dl2) / (math.pi * (r ** 2 + (0.5 * H_SUBSTRATE_M) ** 2)) * (0.5 * H_SUBSTRATE_M)

    return m_h * 1e9, c_f * 1e12


def extract_all():
    assert PCB_PATH.exists(), f"Missing PCB file: {PCB_PATH}"
    text = PCB_PATH.read_text(encoding="utf-8")
    net_map, segments, via_count = parse_kicad_pcb(text)

    by_net = {}
    for s in segments:
        by_net.setdefault(s["net_name"], []).append(s)

    net_summary = {}
    for net_name, segs in sorted(by_net.items()):
        total_len = sum(s["length_mm"] for s in segs)
        r_25 = sum(segment_dc_resistance_mohm(s["length_mm"], s["width_mm"], 25.0) for s in segs)
        r_75 = sum(segment_dc_resistance_mohm(s["length_mm"], s["width_mm"], 75.0) for s in segs)
        l_nh = sum(segment_self_inductance_nh(s["length_mm"], s["width_mm"]) for s in segs)
        widths = [s["width_mm"] for s in segs]
        layers = sorted(set(s["layer"] for s in segs))
        net_summary[net_name] = {
            "segment_count": len(segs),
            "layers": layers,
            "total_length_mm": round(total_len, 2),
            "min_width_mm": round(min(widths), 3),
            "max_width_mm": round(max(widths), 3),
            "r_dc_25c_mohm": round(r_25, 2),
            "r_dc_75c_mohm": round(r_75, 2),
            "l_self_nh": round(l_nh, 2),
        }

    # Compute exact solenoid-switching loop parasitics (+24V + Net-(D2-K))
    sol_agg_segs = by_net.get("+24V", []) + by_net.get("Net-(D2-K)", [])
    semg_vic_segs = (
        by_net.get("sEMG_ANALOG", [])
        + by_net.get("Net-(U2-+)", [])
        + by_net.get("Net-(U2--)", [])
        + by_net.get("Net-(R9-Pad1)", [])
    )

    coupling_pairs = []
    total_abs_m_nh = 0.0
    total_signed_m_nh = 0.0
    total_c_pf = 0.0
    min_clearance_mm = 999.0

    for a_name in ["+24V", "Net-(D2-K)", "VALVE_PWM"]:
        a_segs = by_net.get(a_name, [])
        for v_name in ["sEMG_ANALOG", "Net-(U2-+)", "Net-(U2--)", "Net-(R9-Pad1)", "/V_REF"]:
            v_segs = by_net.get(v_name, [])
            if not a_segs or not v_segs:
                continue
            pair_m_signed = 0.0
            pair_m_abs = 0.0
            pair_c = 0.0
            pair_min_d = 999.0
            for sa in a_segs:
                for sv in v_segs:
                    d = min_dist_between_segments_mm(sa, sv)
                    if d < pair_min_d:
                        pair_min_d = d
                    m_nh, c_pf = neumann_mutual_nh_and_cap_pf(sa, sv)
                    pair_m_signed += m_nh
                    pair_m_abs += abs(m_nh)
                    pair_c += c_pf
            if a_name in ("+24V", "Net-(D2-K)") and v_name in ("sEMG_ANALOG", "Net-(U2-+)", "Net-(U2--)", "Net-(R9-Pad1)"):
                total_abs_m_nh += pair_m_abs
                total_signed_m_nh += pair_m_signed
                total_c_pf += pair_c
                if pair_min_d < min_clearance_mm:
                    min_clearance_mm = pair_min_d
            coupling_pairs.append({
                "aggressor": a_name,
                "victim": v_name,
                "min_3d_distance_mm": round(pair_min_d, 2),
                "mutual_inductance_signed_nh": round(pair_m_signed, 3),
                "mutual_inductance_worst_abs_nh": round(pair_m_abs, 3),
                "mutual_capacitance_pf": round(pair_c, 3),
            })

    # Key extracted SPICE circuit parameters from actual routed board geometry
    l_24v_nh = net_summary.get("+24V", {}).get("l_self_nh", 25.0)
    r_24v_mohm = net_summary.get("+24V", {}).get("r_dc_25c_mohm", 15.0)
    l_drain_nh = net_summary.get("Net-(D2-K)", {}).get("l_self_nh", 20.0)
    r_drain_mohm = net_summary.get("Net-(D2-K)", {}).get("r_dc_25c_mohm", 15.0)
    l_semg_nh = net_summary.get("sEMG_ANALOG", {}).get("l_self_nh", 15.0)
    r_semg_mohm = net_summary.get("sEMG_ANALOG", {}).get("r_dc_25c_mohm", 50.0)
    l_pgnd_nh = net_summary.get("/PGND", {}).get("l_self_nh", 15.0)
    r_pgnd_mohm = net_summary.get("/PGND", {}).get("r_dc_25c_mohm", 15.0)

    # Effective coupling coefficient k = M / sqrt(L_agg * L_vic) bounded physically to [0.0005, 0.25]
    l_agg_loop = max(l_24v_nh + l_drain_nh, 10.0)
    l_vic_loop = max(l_semg_nh + net_summary.get("Net-(U2-+)", {}).get("l_self_nh", 10.0), 10.0)
    k_inductive = min(max(total_abs_m_nh / math.sqrt(l_agg_loop * l_vic_loop), 0.0005), 0.25)

    report = {
        "source_pcb": str(PCB_PATH).replace("\\", "/"),
        "stackup": {
            "layers": 2,
            "substrate": "FR-4 (1.6 mm, eps_r=4.4, eps_eff=3.2)",
            "copper_weight": "1 oz (35 um)",
            "total_routed_segments": len(segments),
            "total_vias": via_count,
        },
        "key_nets": {k: net_summary[k] for k in sorted(net_summary) if k in set(AGGRESSOR_NETS + VICTIM_NETS)},
        "solenoid_to_semg_coupling": {
            "min_3d_clearance_mm": round(min_clearance_mm if min_clearance_mm < 900 else 0.0, 2),
            "total_mutual_inductance_worst_abs_nh": round(total_abs_m_nh, 3),
            "total_mutual_inductance_signed_nh": round(total_signed_m_nh, 3),
            "effective_coupling_k": round(k_inductive, 5),
            "total_mutual_capacitance_pf": round(total_c_pf, 3),
            "spice_l_24v_nh": round(l_24v_nh, 2),
            "spice_r_24v_mohm": round(r_24v_mohm, 2),
            "spice_l_drain_nh": round(l_drain_nh, 2),
            "spice_r_drain_mohm": round(r_drain_mohm, 2),
            "spice_l_pgnd_nh": round(l_pgnd_nh, 2),
            "spice_r_pgnd_mohm": round(r_pgnd_mohm, 2),
            "spice_l_semg_nh": round(l_semg_nh, 2),
            "spice_r_semg_mohm": round(r_semg_mohm, 2),
        },
        "pairwise_coupling": sorted(coupling_pairs, key=lambda x: x["min_3d_distance_mm"]),
    }

    for p in (OUT_PROOF, OUT_PORTAL):
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print(
        f"[PCB-RLC] Extracted {len(segments)} copper segments ({via_count} vias) from {PCB_PATH.name} | "
        f"+24V: L={l_24v_nh:.1f} nH, R={r_24v_mohm:.1f} mOhm | "
        f"Drain Net-(D2-K): L={l_drain_nh:.1f} nH, R={r_drain_mohm:.1f} mOhm | "
        f"24V->sEMG min clearance={report['solenoid_to_semg_coupling']['min_3d_clearance_mm']} mm, "
        f"M_worst={total_abs_m_nh:.2f} nH (k={k_inductive:.4f}), C_mut={total_c_pf:.2f} pF"
    )
    return report


if __name__ == "__main__":
    extract_all()
