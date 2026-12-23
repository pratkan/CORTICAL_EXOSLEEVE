import argparse
import json
import math
import shutil
import subprocess
from pathlib import Path

import numpy as np

# ---------------------------------------------------------------------------
# Parameterized CNC 6061-T6 Manifold Specification (edit here to match CAD)
# ---------------------------------------------------------------------------
MANIFOLD_SPEC = {
    "block_width_mm": 30.0,         # X footprint (square 30 x 30 mm)
    "block_depth_mm": 30.0,         # Y footprint (square 30 x 30 mm)
    "block_height_mm": 25.0,        # Z height
    "main_bore_dia_mm": 8.8,        # G1/8" BSPP tap drill diameter
    "cross_bore_dia_mm": 8.8,       # Perpendicular G1/8" BSPP gallery
    "thin_block_width_mm": 20.0,    # Red-team compact counterfactual
    "thin_bore_dia_mm": 11.8,       # G1/4" BSPP tap drill (4.1 mm wall)
    "p_nominal_mpa": 3.183,         # 1,000 N / pi*(10 mm)^2 (31.83 bar)
    "p_water_hammer_mpa": 5.08,     # Gate 4B peak dynamic pressure (50.8 bar)
    "thread_kf_sensitivity": 2.0,   # Unmodeled G1/8" thread-root notch factor
}

MAT_6061_T6 = {
    "name": "AL6061_T6",
    "E_mpa": 68900.0,
    "nu": 0.33,
    "sy_mpa": 276.0,
    "sut_mpa": 310.0,
    "se_prime_mpa": 96.5,           # 5e8-cycle rotating-beam strength (ASM/Shigley)
    "marin": {
        "ka_surface_cnc_bore": 0.85,
        "kb_size": 0.90,
        "kc_load_biaxial": 1.00,
        "kd_temp_60c": 1.00,
        "ke_reliability_99pct": 0.814,
        "kmisc_anodize_fretting": 0.90,
    },
}

# Orthotropic FDM PETG-CF with worst-case build axis along Y (peak hoop tension)
MAT_PETG_CF_ORTHO = {
    "name": "PETG_CF_ORTHO_Y",
    "E1": 5200.0, "E2": 1600.0, "E3": 5200.0,
    "nu12": 0.35, "nu13": 0.35, "nu23": 0.1077,
    "G12": 850.0, "G13": 1900.0, "G23": 850.0,
    "sy_interlayer_mpa": 22.0,
    "sut_interlayer_mpa": 22.0,
    "se_interlayer_mpa": 8.8,       # Conservative 1e7-cycle Z-bond fatigue (~0.40 * Sut)
}

# CalculiX / Abaqus C3D20R canonical 20-node reference coordinates & (iu, iv, iw) offsets
C3D20R_REF = np.array([
    [-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
    [-1, -1, 1],  [1, -1, 1],  [1, 1, 1],  [-1, 1, 1],
    [0, -1, -1],  [1, 0, -1],  [0, 1, -1], [-1, 0, -1],
    [0, -1, 1],   [1, 0, 1],   [0, 1, 1],  [-1, 0, 1],
    [-1, -1, 0],  [1, -1, 0],  [1, 1, 0],  [-1, 1, 0],
], dtype=float)

C3D20R_OFFSETS = [(int(r[0] + 1), int(r[1] + 1), int(r[2] + 1)) for r in C3D20R_REF]

_G = 1.0 / math.sqrt(3.0)
GAUSS_2X2X2 = [(sx * _G, sy * _G, sz * _G) for sz in (-1, 1) for sy in (-1, 1) for sx in (-1, 1)]
CORNERS_8 = [tuple(float(v) for v in C3D20R_REF[i]) for i in range(8)]


def dN_dnat(xi: float, eta: float, zeta: float) -> np.ndarray:
    """Exact derivatives dN/d(xi, eta, zeta) of shape (3, 20) for C3D20R."""
    dN = np.zeros((3, 20), dtype=float)
    for i, (ri, si, ti) in enumerate(C3D20R_REF):
        if i < 8:
            ax = 1.0 + ri * xi
            ay = 1.0 + si * eta
            az = 1.0 + ti * zeta
            t = ri * xi + si * eta + ti * zeta - 2.0
            dN[0, i] = 0.125 * ri * ay * az * (t + ax)
            dN[1, i] = 0.125 * si * ax * az * (t + ay)
            dN[2, i] = 0.125 * ti * ax * ay * (t + az)
        elif ri == 0.0:
            ay = 1.0 + si * eta
            az = 1.0 + ti * zeta
            q = 1.0 - xi * xi
            dN[0, i] = -0.5 * xi * ay * az
            dN[1, i] = 0.25 * q * si * az
            dN[2, i] = 0.25 * q * ay * ti
        elif si == 0.0:
            ax = 1.0 + ri * xi
            az = 1.0 + ti * zeta
            q = 1.0 - eta * eta
            dN[0, i] = 0.25 * ri * q * az
            dN[1, i] = -0.5 * eta * ax * az
            dN[2, i] = 0.25 * ax * q * ti
        else:
            ax = 1.0 + ri * xi
            ay = 1.0 + si * eta
            q = 1.0 - zeta * zeta
            dN[0, i] = 0.25 * ri * ay * q
            dN[1, i] = 0.25 * ax * si * q
            dN[2, i] = -0.5 * zeta * ax * ay
    return dN


_CHECK_MATS = [(pt, dN_dnat(*pt)) for pt in (CORNERS_8 + GAUSS_2X2X2)]


def build_quarter_ogrid_c3d20r(
    a_mm: float,
    half_w_mm: float,
    height_mm: float,
    nr: int,
    nt: int,
    nz: int,
    radial_exp: float = 1.4,
):
    """Structured quarter-symmetry square block with circular bore, 100% C3D20R."""
    assert nt % 2 == 0, "nt must be even so theta = pi/4 lands on a mesh node"
    assert a_mm < half_w_mm, "Bore radius must be smaller than block half-width"

    node_map: dict[tuple[int, int, int], int] = {}
    nodes: dict[int, tuple[float, float, float]] = {}
    next_nid = 1

    def get_node(iu: int, iv: int, iw: int) -> int:
        nonlocal next_nid
        key = (iu, iv, iw)
        if key in node_map:
            return node_map[key]
        xi = iu / (2.0 * nr)
        rho = xi ** radial_exp
        half_nt = nt
        if iv == 0:
            theta = 0.0
            x_out, y_out = half_w_mm, 0.0
            ct, st = 1.0, 0.0
        elif iv == 2 * nt:
            theta = 0.5 * math.pi
            x_out, y_out = 0.0, half_w_mm
            ct, st = 0.0, 1.0
        elif iv <= half_nt:
            theta = 0.25 * math.pi * (iv / half_nt)
            ct, st = math.cos(theta), math.sin(theta)
            x_out, y_out = half_w_mm, half_w_mm * math.tan(theta)
        else:
            theta = 0.25 * math.pi * (1.0 + (iv - half_nt) / half_nt)
            ct, st = math.cos(theta), math.sin(theta)
            x_out, y_out = half_w_mm / math.tan(theta), half_w_mm

        x = (1.0 - rho) * (a_mm * ct) + rho * x_out
        y = (1.0 - rho) * (a_mm * st) + rho * y_out
        z = height_mm * (iw / (2.0 * nz))
        if iv == 0:
            y = 0.0
        elif iv == 2 * nt:
            x = 0.0
        node_map[key] = next_nid
        nodes[next_nid] = (x, y, z)
        next_nid += 1
        return node_map[key]

    elems: list[tuple[int, list[int]]] = []
    meta: list[tuple[int, int, int]] = []
    eid = 1
    for iz in range(nz):
        for it in range(nt):
            for ir in range(nr):
                conn = [get_node(2 * ir + du, 2 * it + dv, 2 * iz + dw) for (du, dv, dw) in C3D20R_OFFSETS]
                elems.append((eid, conn))
                meta.append((ir, it, iz))
                eid += 1

    # Strict Jacobian validation across all 8 corners and all 8 reduced Gauss points
    min_j_corner = float("inf")
    min_j_gauss = float("inf")
    for _, conn in elems:
        xyz = np.array([nodes[nid] for nid in conn], dtype=float)
        for idx, (_, dN) in enumerate(_CHECK_MATS):
            det_j = float(np.linalg.det(dN @ xyz))
            if idx < 8:
                min_j_corner = min(min_j_corner, det_j)
            else:
                min_j_gauss = min(min_j_gauss, det_j)
    if min_j_corner <= 0.0 or min_j_gauss <= 0.0:
        raise RuntimeError(f"Non-positive C3D20R Jacobian: corner={min_j_corner:.4e}, gauss={min_j_gauss:.4e}")

    bore_nids = sorted(nid for nid, (x, y, _) in nodes.items() if abs(math.hypot(x, y) - a_mm) < 1e-4)
    y0_bore_nids = sorted(nid for nid in bore_nids if abs(nodes[nid][1]) < 1e-6)
    xsym_nids = sorted(nid for nid, (x, _, _) in nodes.items() if abs(x) < 1e-6)
    ysym_nids = sorted(nid for nid, (_, y, _) in nodes.items() if abs(y) < 1e-6)
    zsym_nids = sorted(nid for nid, (_, _, z) in nodes.items() if abs(z) < 1e-6)

    return {
        "nodes": nodes,
        "elems": elems,
        "meta": meta,
        "nr": nr,
        "nt": nt,
        "nz": nz,
        "bore_nids": bore_nids,
        "y0_bore_nids": y0_bore_nids,
        "xsym_nids": xsym_nids,
        "ysym_nids": ysym_nids,
        "zsym_nids": zsym_nids,
        "min_jac_corner": min_j_corner,
        "min_jac_gauss": min_j_gauss,
    }


def _fmt_int_lines(ids: list[int], per_line: int = 10) -> list[str]:
    out = []
    for i in range(0, len(ids), per_line):
        chunk = ids[i : i + per_line]
        line = ", ".join(str(x) for x in chunk)
        if i + per_line < len(ids):
            line += ","
        out.append(line)
    return out


def write_inp(
    inp_path: Path,
    title: str,
    mesh: dict,
    material: dict,
    dloads: list[tuple[str, str, float]],
    elsets_extra: dict[str, list[int]],
) -> None:
    lines = [f"*HEADING", title, "*NODE, NSET=NALL"]
    for nid in sorted(mesh["nodes"]):
        x, y, z = mesh["nodes"][nid]
        lines.append(f"{nid}, {x:.6f}, {y:.6f}, {z:.6f}")

    lines.append("*ELEMENT, TYPE=C3D20R, ELSET=EALL")
    for eid, c in mesh["elems"]:
        lines.append(f"{eid}, " + ", ".join(str(n) for n in c[:15]) + ",")
        lines.append(", ".join(str(n) for n in c[15:]))

    for name, nids in (("XSYM", mesh["xsym_nids"]), ("YSYM", mesh["ysym_nids"]), ("ZSYM", mesh["zsym_nids"])):
        lines.append(f"*NSET, NSET={name}")
        lines.extend(_fmt_int_lines(nids))

    for eset_name, eids in elsets_extra.items():
        lines.append(f"*ELSET, ELSET={eset_name}")
        lines.extend(_fmt_int_lines(eids))

    mat_name = material["name"]
    lines.append(f"*MATERIAL, NAME={mat_name}")
    if "E_mpa" in material:
        lines.append("*ELASTIC")
        lines.append(f"{material['E_mpa']:.2f}, {material['nu']:.4f}")
    else:
        lines.append("*ELASTIC, TYPE=ENGINEERING CONSTANTS")
        lines.append(
            f"{material['E1']:.1f}, {material['E2']:.1f}, {material['E3']:.1f}, "
            f"{material['nu12']:.4f}, {material['nu13']:.4f}, {material['nu23']:.4f}, "
            f"{material['G12']:.1f}, {material['G13']:.1f}"
        )
        lines.append(f"{material['G23']:.1f}")

    lines.append(f"*SOLID SECTION, ELSET=EALL, MATERIAL={mat_name}")
    lines.append("*BOUNDARY")
    lines.append("XSYM, 1, 1, 0.0")
    lines.append("YSYM, 2, 2, 0.0")
    lines.append("ZSYM, 3, 3, 0.0")
    lines.append("*STEP")
    lines.append("*STATIC")
    lines.append("*DLOAD")
    for eset, face, pressure in dloads:
        lines.append(f"{eset}, {face}, {pressure:.6f}")
    lines.append("*NODE FILE")
    lines.append("U")
    lines.append("*EL FILE")
    lines.append("S")
    lines.append("*END STEP")
    inp_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def parse_frd(frd_path: Path):
    """Parse nodal DISP and extrapolated STRESS tensors from CalculiX ASCII .frd."""
    disps: dict[int, tuple[float, float, float]] = {}
    stresses: dict[int, tuple[float, float, float, float, float, float]] = {}
    mode = None
    with frd_path.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith(" -4"):
                if "DISP" in line:
                    mode = "DISP"
                elif "STRESS" in line:
                    mode = "STRESS"
                else:
                    mode = None
                continue
            if line.startswith(" -3"):
                mode = None
                continue
            if mode is not None and line.startswith(" -1"):
                nid = int(line[3:13])
                if mode == "DISP" and len(line) >= 49:
                    disps[nid] = (float(line[13:25]), float(line[25:37]), float(line[37:49]))
                elif mode == "STRESS" and len(line) >= 85:
                    stresses[nid] = (
                        float(line[13:25]), float(line[25:37]), float(line[37:49]),
                        float(line[49:61]), float(line[61:73]), float(line[73:85]),
                    )
    if not stresses or not disps:
        raise RuntimeError(f"Missing DISP or STRESS blocks in {frd_path}")
    return disps, stresses


def vm_and_s1(s: tuple[float, float, float, float, float, float]) -> tuple[float, float]:
    sxx, syy, szz, sxy, syz, szx = s
    vm2 = 0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2 + 6.0 * (sxy * sxy + syz * syz + szx * szx))
    mat = np.array([[sxx, sxy, szx], [sxy, syy, syz], [szx, syz, szz]], dtype=float)
    s1 = float(np.max(np.linalg.eigvalsh(mat)))
    return math.sqrt(max(0.0, vm2)), s1


def run_ccx(ccx_bin: str, inp_path: Path) -> dict:
    stem = inp_path.stem
    proc = subprocess.run(
        [ccx_bin, "-i", stem],
        cwd=str(inp_path.parent),
        capture_output=True,
        text=True,
        check=False,
    )
    combined = (proc.stdout or "") + "\n" + (proc.stderr or "")
    if proc.returncode != 0 or "*ERROR" in combined.upper():
        raise RuntimeError(f"ccx failed on {inp_path.name}:\n{combined[-2500:]}")
    frd_path = inp_path.parent / f"{stem}.frd"
    if not frd_path.exists():
        raise RuntimeError(f"ccx did not produce {frd_path.name}:\n{combined[-2000:]}")
    disps, stresses = parse_frd(frd_path)
    return {"disps": disps, "stresses": stresses}


def summarize_solve(mesh: dict, res: dict) -> dict:
    disps = res["disps"]
    stresses = res["stresses"]
    max_disp = max(math.sqrt(u[0] ** 2 + u[1] ** 2 + u[2] ** 2) for u in disps.values())
    all_vm, all_s1, bore_vm, bore_syy = [], [], [], []
    for nid, s in stresses.items():
        vm, s1 = vm_and_s1(s)
        all_vm.append(vm)
        all_s1.append(s1)
    for nid in mesh["bore_nids"]:
        vm, _ = vm_and_s1(stresses[nid])
        bore_vm.append(vm)
        bore_syy.append(stresses[nid][1])
    y0_hoop = [stresses[nid][1] for nid in mesh["y0_bore_nids"]]
    return {
        "n_nodes": len(mesh["nodes"]),
        "n_elems": len(mesh["elems"]),
        "min_jac_corner": round(mesh["min_jac_corner"], 6),
        "min_jac_gauss": round(mesh["min_jac_gauss"], 6),
        "max_disp_mm": round(max_disp, 6),
        "max_vm_mpa": round(max(all_vm), 4),
        "max_s1_mpa": round(max(all_s1), 4),
        "bore_max_vm_mpa": round(max(bore_vm), 4),
        "bore_y0_hoop_syy_mpa": round(max(y0_hoop), 4),
        "bore_max_syy_mpa": round(max(bore_syy), 4),
    }


def lame_closed_end(p_mpa: float, a_mm: float, b_mm: float) -> dict:
    k2 = (b_mm / a_mm) ** 2
    sig_t = p_mpa * (k2 + 1.0) / (k2 - 1.0)
    sig_r = -p_mpa
    sig_z = p_mpa / (k2 - 1.0)
    vm = math.sqrt(0.5 * ((sig_t - sig_r) ** 2 + (sig_r - sig_z) ** 2 + (sig_z - sig_t) ** 2))
    return {"sigma_theta_mpa": sig_t, "sigma_r_mpa": sig_r, "sigma_z_mpa": sig_z, "sigma_vm_mpa": vm}


def asme_vv20_gci(phi1: float, phi2: float, phi3: float, n1: int, n2: int, n3: int) -> dict:
    """Celik et al. (2008) / ASME V&V 20 3-level Grid Convergence Index (1=fine, 3=coarse)."""
    h1, h2, h3 = (1.0 / n1) ** (1.0 / 3.0), (1.0 / n2) ** (1.0 / 3.0), (1.0 / n3) ** (1.0 / 3.0)
    r21, r32 = h2 / h1, h3 / h2
    e21, e32 = phi2 - phi1, phi3 - phi2
    if abs(e21) < 1e-6:
        return {
            "r21": round(r21, 4), "r32": round(r32, 4),
            "apparent_order_p": None, "phi_ext_mpa": round(phi1, 4),
            "gci_fine_pct": 0.0, "gci_med_pct": 0.0, "asymptotic_ratio": 1.0,
        }
    s = 1.0 if (e32 / e21) >= 0.0 else -1.0
    p = 2.0
    for _ in range(80):
        q = math.log(max(1e-12, (r21 ** p - s) / (r32 ** p - s)))
        p_new = abs(math.log(max(1e-12, abs(e32 / e21))) + q) / math.log(r21)
        p_new = max(0.25, min(6.0, p_new))
        if abs(p_new - p) < 1e-6:
            p = p_new
            break
        p = 0.5 * (p + p_new)
    p_eff = max(0.5, min(4.0, p))
    denom21 = max(1e-9, r21 ** p_eff - 1.0)
    denom32 = max(1e-9, r32 ** p_eff - 1.0)
    phi_ext = (r21 ** p_eff * phi1 - phi2) / denom21
    gci_fine = 1.25 * abs((phi1 - phi2) / phi1) / denom21 * 100.0
    gci_med = 1.25 * abs((phi2 - phi3) / phi2) / denom32 * 100.0
    asym_ratio = gci_med / (r21 ** p_eff * gci_fine) if gci_fine > 1e-9 else 1.0
    return {
        "r21": round(r21, 4),
        "r32": round(r32, 4),
        "apparent_order_p_raw": round(p, 4),
        "apparent_order_p_used": round(p_eff, 4),
        "phi_ext_mpa": round(phi_ext, 4),
        "gci_fine_pct": round(gci_fine, 4),
        "gci_med_pct": round(gci_med, 4),
        "asymptotic_ratio": round(asym_ratio, 4),
    }


def fatigue_margins_r0(sigma_max_mpa: float, se_mpa: float, sy_mpa: float, sut_mpa: float) -> dict:
    """Modified Goodman, Soderberg, Gerber, and Langer static yield SF for R = 0 loading."""
    sa = 0.5 * sigma_max_mpa
    sm = 0.5 * sigma_max_mpa
    n_goodman = 1.0 / (sa / se_mpa + sm / sut_mpa)
    n_soderberg = 1.0 / (sa / se_mpa + sm / sy_mpa)
    a_q = (sm / sut_mpa) ** 2
    b_q = sa / se_mpa
    n_gerber = (-b_q + math.sqrt(b_q * b_q + 4.0 * a_q)) / (2.0 * a_q) if a_q > 1e-12 else se_mpa / sa
    n_yield = sy_mpa / sigma_max_mpa
    return {
        "sigma_max_mpa": round(sigma_max_mpa, 3),
        "sigma_a_mpa": round(sa, 3),
        "sigma_m_mpa": round(sm, 3),
        "goodman_sf": round(n_goodman, 3),
        "soderberg_sf": round(n_soderberg, 3),
        "gerber_sf": round(n_gerber, 3),
        "yield_sf": round(n_yield, 3),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--require-ccx", action="store_true", help="Fail if calculix-ccx is unavailable")
    args = parser.parse_args()

    out_dir = Path("verification/fea/manifold_decks")
    out_dir.mkdir(parents=True, exist_ok=True)

    a_main = 0.5 * MANIFOLD_SPEC["main_bore_dia_mm"]
    a_cross = 0.5 * MANIFOLD_SPEC["cross_bore_dia_mm"]
    half_w = 0.5 * MANIFOLD_SPEC["block_width_mm"]
    half_h = 0.5 * MANIFOLD_SPEC["block_height_mm"]
    p_wh = MANIFOLD_SPEC["p_water_hammer_mpa"]
    p_nom = MANIFOLD_SPEC["p_nominal_mpa"]
    wall_min = half_w - a_main

    # Closed-end axial cap traction for square quarter-block (force balance)
    a_bore_q = 0.25 * math.pi * a_main * a_main
    a_net_q = half_w * half_w - a_bore_q
    sig_z_cap = p_wh * (a_bore_q / a_net_q)

    # Analytical Lamé references (inscribed circle b=15.0 mm & area-equiv b=16.93 mm)
    b_area_equiv = half_w * math.sqrt(4.0 / math.pi)
    lame_insc = lame_closed_end(p_wh, a_main, half_w)
    lame_area = lame_closed_end(p_wh, a_main, b_area_equiv)

    # Marin-corrected 6061-T6 fatigue strength (N = 5e8 reference)
    marin_prod = 1.0
    for val in MAT_6061_T6["marin"].values():
        marin_prod *= val
    se_6061 = MAT_6061_T6["se_prime_mpa"] * marin_prod

    # Build all 8 structured C3D20R meshes (Model A 3-level, Model B 3-level + PETG-CF, Model C) and validate Jacobians
    a_levels = [
        ("a_coarse", 4, 8, 2),
        ("a_medium", 6, 12, 3),
        ("a_fine", 9, 18, 5),
    ]
    b_levels = [
        ("b_cross_coarse", 4, 8, 2),
        ("b_cross_medium", 6, 12, 3),
        ("b_cross_6061", 9, 18, 5),
    ]
    meshes = {}
    for name, nr, nt, nz in a_levels:
        meshes[name] = build_quarter_ogrid_c3d20r(a_main, half_w, half_h, nr, nt, nz, radial_exp=1.4)
    for name, nr, nt, nz in b_levels:
        meshes[name] = build_quarter_ogrid_c3d20r(a_cross, half_w, wall_min, nr, nt, nz, radial_exp=1.4)

    a_thin = 0.5 * MANIFOLD_SPEC["thin_bore_dia_mm"]
    hw_thin = 0.5 * MANIFOLD_SPEC["thin_block_width_mm"]
    meshes["c_thin"] = build_quarter_ogrid_c3d20r(a_thin, hw_thin, half_h, 6, 12, 3, radial_exp=1.4)
    a_bore_thin_q = 0.25 * math.pi * a_thin * a_thin
    sig_z_thin = p_wh * (a_bore_thin_q / (hw_thin * hw_thin - a_bore_thin_q))
    lame_thin = lame_closed_end(p_wh, a_thin, hw_thin * math.sqrt(4.0 / math.pi))

    # Write Model A & Model C decks immediately (independent of Model A solve)
    for name, _, _, _ in a_levels:
        m = meshes[name]
        el_bore = [eid for (eid, _), (ir, _, _) in zip(m["elems"], m["meta"]) if ir == 0]
        el_top = [eid for (eid, _), (_, _, iz) in zip(m["elems"], m["meta"]) if iz == m["nz"] - 1]
        write_inp(
            out_dir / f"{name}.inp",
            f"Cortical Exosleeve 6061-T6 Manifold {name} (G1/8, P_wh={p_wh} MPa)",
            m, MAT_6061_T6,
            [("EBORE", "P6", p_wh), ("ETOP", "P2", -sig_z_cap)],
            {"EBORE": el_bore, "ETOP": el_top},
        )

    mt = meshes["c_thin"]
    el_bore_t = [eid for (eid, _), (ir, _, _) in zip(mt["elems"], mt["meta"]) if ir == 0]
    el_top_t = [eid for (eid, _), (_, _, iz) in zip(mt["elems"], mt["meta"]) if iz == mt["nz"] - 1]
    write_inp(
        out_dir / "c_thinwall_6061.inp",
        f"Cortical Exosleeve Compact 20x20 G1/4 Thin-Wall Counterfactual (P_wh={p_wh} MPa)",
        mt, MAT_6061_T6,
        [("EBORE", "P6", p_wh), ("ETOP", "P2", -sig_z_thin)],
        {"EBORE": el_bore_t, "ETOP": el_top_t},
    )

    # Check if CalculiX ccx is installed
    ccx_bin = shutil.which("ccx") or shutil.which("calculix-ccx")
    def _write_model_b_deck(fname: str, title: str, m: dict, mat: dict, hoop_mpa: float):
        el_bore_b = [eid for (eid, _), (ir, _, _) in zip(m["elems"], m["meta"]) if ir == 0]
        el_out_x = [eid for (eid, _), (ir, it, _) in zip(m["elems"], m["meta"]) if ir == m["nr"] - 1 and it < m["nt"] // 2]
        el_out_y = [eid for (eid, _), (ir, it, _) in zip(m["elems"], m["meta"]) if ir == m["nr"] - 1 and it >= m["nt"] // 2]
        write_inp(
            out_dir / fname, title, m, mat,
            [("EBORE", "P6", p_wh), ("E_OUT_X", "P4", -sig_z_cap), ("E_OUT_Y", "P4", -hoop_mpa)],
            {"EBORE": el_bore_b, "E_OUT_X": el_out_x, "E_OUT_Y": el_out_y},
        )

    if not ccx_bin:
        # Write preview Model B 3-level + PETG-CF decks using analytical Lame hoop stress
        for name, _, _, _ in b_levels:
            _write_model_b_deck(
                f"{name}.inp",
                f"Manifold Cross-Port Sub-Model {name} CNC 6061-T6 (preview analytical hoop)",
                meshes[name], MAT_6061_T6, lame_insc["sigma_theta_mpa"],
            )
        _write_model_b_deck(
            "b_cross_petgcf.inp",
            "Manifold Cross-Port Sub-Model Rev 1 FDM PETG-CF (preview analytical hoop)",
            meshes["b_cross_6061"], MAT_PETG_CF_ORTHO, lame_insc["sigma_theta_mpa"],
        )
        if args.require_ccx:
            raise RuntimeError("calculix-ccx not found and --require-ccx was passed")

        all_jac_ok = all(m["min_jac_corner"] > 0.0 and m["min_jac_gauss"] > 0.0 for m in meshes.values())
        assert all_jac_ok, "Negative Jacobian detected in one or more C3D20R meshes!"
        existing_p = Path("proofs/manifold_block_fea_report.json")
        preserve_native = (
            existing_p.exists()
            and json.loads(existing_p.read_text(encoding="utf-8")).get("engine") == "native_calculix_ccx_c3d20r"
        )
        if not preserve_native:
            report = {
                "gate": "MANIFOLD-BLOCK_6061T6_C3D20R_FEA_AND_GOODMAN_FATIGUE",
                "engine": "local_c3d20r_mesh_verified_pending_ci_ccx",
                "pass": None,
                "spec": MANIFOLD_SPEC,
                "derived_geometry": {
                    "min_wall_g18_mm": round(wall_min, 3),
                    "min_wall_thin_g14_mm": round(hw_thin - a_thin, 3),
                    "area_equiv_outer_r_mm": round(b_area_equiv, 3),
                    "closed_end_axial_stress_mpa": round(sig_z_cap, 4),
                },
                "material_6061_t6": {"se_corrected_mpa": round(se_6061, 3), **MAT_6061_T6},
                "analytical_lame_area_equiv_mpa": {k: round(v, 4) for k, v in lame_area.items()},
                "mesh_jacobian_checks": {
                    k: {
                        "n_elems": len(m["elems"]),
                        "n_nodes": len(m["nodes"]),
                        "min_jac_corner": round(m["min_jac_corner"], 6),
                        "min_jac_gauss": round(m["min_jac_gauss"], 6),
                    }
                    for k, m in meshes.items()
                },
            }
            for target in (Path("proofs/manifold_block_fea_report.json"), Path("portal/proofs/manifold_block_fea_report.json")):
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(
            f"[MANIFOLD-FEA LOCAL-MESH-OK] Local ccx not found. Validated 100% positive Jacobians on all 8 C3D20R decks "
            f"(Model A & Model B 3-level: 64 -> 216 -> 810 elems) | "
            f"Native CI report preserved={preserve_native} | Push to GitHub Actions to run native ccx."
        )
        return

    # Execute Model A 3-level GCI natively in CalculiX ccx
    a_results = {}
    for name, _, _, _ in a_levels:
        res = run_ccx(ccx_bin, out_dir / f"{name}.inp")
        a_results[name] = summarize_solve(meshes[name], res)

    gci = asme_vv20_gci(
        a_results["a_fine"]["bore_max_vm_mpa"],
        a_results["a_medium"]["bore_max_vm_mpa"],
        a_results["a_coarse"]["bore_max_vm_mpa"],
        a_results["a_fine"]["n_elems"],
        a_results["a_medium"]["n_elems"],
        a_results["a_coarse"]["n_elems"],
    )
    lame_err_pct = abs(a_results["a_fine"]["bore_max_vm_mpa"] - lame_area["sigma_vm_mpa"]) / lame_area["sigma_vm_mpa"] * 100.0

    # Couple Model A fine-grid solved hoop stress straight into Model B 3-level cross-port sweep
    hoop_from_a = a_results["a_fine"]["bore_y0_hoop_syy_mpa"]
    b_results = {}
    for name, _, _, _ in b_levels:
        _write_model_b_deck(
            f"{name}.inp",
            f"Manifold Cross-Port Sub-Model {name} CNC 6061-T6 (coupled to Model A)",
            meshes[name], MAT_6061_T6, hoop_from_a,
        )
        b_results[name] = summarize_solve(meshes[name], run_ccx(ccx_bin, out_dir / f"{name}.inp"))

    gci_b = asme_vv20_gci(
        b_results["b_cross_6061"]["bore_max_vm_mpa"],
        b_results["b_cross_medium"]["bore_max_vm_mpa"],
        b_results["b_cross_coarse"]["bore_max_vm_mpa"],
        b_results["b_cross_6061"]["n_elems"],
        b_results["b_cross_medium"]["n_elems"],
        b_results["b_cross_coarse"]["n_elems"],
    )

    _write_model_b_deck(
        "b_cross_petgcf.inp",
        "Manifold Cross-Port Sub-Model Rev 1 FDM PETG-CF Autopsy (coupled to Model A, fine mesh)",
        meshes["b_cross_6061"], MAT_PETG_CF_ORTHO, hoop_from_a,
    )
    b_6061 = b_results["b_cross_6061"]
    b_petg = summarize_solve(meshes["b_cross_6061"], run_ccx(ccx_bin, out_dir / "b_cross_petgcf.inp"))
    c_thin = summarize_solve(mt, run_ccx(ccx_bin, out_dir / "c_thinwall_6061.inp"))

    # Fatigue calculations (R = 0 pulsating load cycle) + thread-root Kf sensitivity sweep
    sig_vm_a = a_results["a_fine"]["bore_max_vm_mpa"]
    sig_vm_b = b_6061["bore_max_vm_mpa"]
    sig_vm_b_nom = sig_vm_b * (p_nom / p_wh)
    kf_th = MANIFOLD_SPEC["thread_kf_sensitivity"]

    fat_single_wh = fatigue_margins_r0(sig_vm_a, se_6061, MAT_6061_T6["sy_mpa"], MAT_6061_T6["sut_mpa"])
    fat_cross_nom = fatigue_margins_r0(sig_vm_b_nom, se_6061, MAT_6061_T6["sy_mpa"], MAT_6061_T6["sut_mpa"])
    fat_cross_wh = fatigue_margins_r0(sig_vm_b, se_6061, MAT_6061_T6["sy_mpa"], MAT_6061_T6["sut_mpa"])
    fat_cross_wh_thread = fatigue_margins_r0(sig_vm_b * kf_th, se_6061, MAT_6061_T6["sy_mpa"], MAT_6061_T6["sut_mpa"])

    kf_sweep = {
        "breakeven_kf_goodman_sf1_pwh": round(fat_cross_wh["goodman_sf"], 3),
        "breakeven_kf_goodman_sf1_pnom": round(fat_cross_nom["goodman_sf"], 3),
    }
    for kf_val in (1.0, 1.5, 2.0, 2.5, 3.0):
        key = f"kf_{str(kf_val).replace('.', 'p')}"
        kf_sweep[key] = {
            "kf": kf_val,
            "pwh_5p08mpa": fatigue_margins_r0(sig_vm_b * kf_val, se_6061, MAT_6061_T6["sy_mpa"], MAT_6061_T6["sut_mpa"]),
            "pnom_1000n": fatigue_margins_r0(sig_vm_b_nom * kf_val, se_6061, MAT_6061_T6["sy_mpa"], MAT_6061_T6["sut_mpa"]),
        }

    # Rev 1 PETG-CF interlayer direction = Y (peak tensile stress syy)
    petg_syy = b_petg["bore_max_syy_mpa"]
    fat_petg = fatigue_margins_r0(
        petg_syy,
        MAT_PETG_CF_ORTHO["se_interlayer_mpa"],
        MAT_PETG_CF_ORTHO["sy_interlayer_mpa"],
        MAT_PETG_CF_ORTHO["sut_interlayer_mpa"],
    )

    kt_cross_eff = sig_vm_b / sig_vm_a
    thin_penalty_pct = (c_thin["bore_max_vm_mpa"] - sig_vm_a) / sig_vm_a * 100.0
    all_jac_pos = all(m["min_jac_corner"] > 0.0 and m["min_jac_gauss"] > 0.0 for m in meshes.values())

    checks = {
        "all_8_c3d20r_meshes_positive_jacobian": bool(all_jac_pos),
        "model_a_3level_gci_below_2pct": bool(gci["gci_fine_pct"] < 2.0),
        "model_b_3level_gci_below_2pct": bool(gci_b["gci_fine_pct"] < 2.0),
        "model_a_matches_lame_area_equiv_within_5pct": bool(lame_err_pct <= 5.0),
        "rev2_6061_single_bore_yield_sf_above_15x": bool(fat_single_wh["yield_sf"] >= 15.0),
        "rev2_6061_crossbore_yield_sf_above_6x": bool(fat_cross_wh["yield_sf"] >= 6.0),
        "rev2_6061_crossbore_goodman_sf_above_2p5x": bool(fat_cross_wh["goodman_sf"] >= 2.5),
        "rev2_6061_crossbore_nom_goodman_sf_above_4x": bool(fat_cross_nom["goodman_sf"] >= 4.0),
        "rev2_6061_thread_root_kf2_goodman_sf_above_1p25x": bool(fat_cross_wh_thread["goodman_sf"] >= 1.25),
        "rev2_6061_thread_root_kf2p5_goodman_sf_above_1p0x": bool(kf_sweep["kf_2p5"]["pwh_5p08mpa"]["goodman_sf"] >= 1.0),
        "rev1_petgcf_manifold_interlayer_fatigue_failure_exposed": bool(fat_petg["goodman_sf"] < 1.0),
        "thin_wall_g14_penalty_exposed_gt_25pct": bool(thin_penalty_pct >= 25.0),
    }
    all_pass = all(checks.values())

    report = {
        "gate": "MANIFOLD-BLOCK_6061T6_C3D20R_FEA_AND_GOODMAN_FATIGUE",
        "engine": "native_calculix_ccx_c3d20r",
        "pass": all_pass,
        "checks": checks,
        "spec": MANIFOLD_SPEC,
        "derived_geometry": {
            "min_wall_g18_mm": round(wall_min, 3),
            "min_wall_thin_g14_mm": round(hw_thin - a_thin, 3),
            "area_equiv_outer_r_mm": round(b_area_equiv, 3),
            "closed_end_axial_stress_mpa": round(sig_z_cap, 4),
            "effective_crossbore_kt_vs_single": round(kt_cross_eff, 3),
            "thin_wall_stress_penalty_pct": round(thin_penalty_pct, 2),
        },
        "material_6061_t6": {"se_corrected_mpa": round(se_6061, 3), **MAT_6061_T6},
        "model_a_single_bore_convergence": {
            "coarse": a_results["a_coarse"],
            "medium": a_results["a_medium"],
            "fine": a_results["a_fine"],
            "lame_inscribed_mpa": {k: round(v, 4) for k, v in lame_insc.items()},
            "lame_area_equiv_mpa": {k: round(v, 4) for k, v in lame_area.items()},
            "lame_area_equiv_err_pct": round(lame_err_pct, 3),
            "asme_vv20_gci": gci,
        },
        "model_b_crossbore_submodel": {
            "applied_hoop_from_model_a_mpa": round(hoop_from_a, 4),
            "coarse": b_results["b_cross_coarse"],
            "medium": b_results["b_cross_medium"],
            "fine": b_results["b_cross_6061"],
            "asme_vv20_gci": gci_b,
            "rev2_6061_t6": b_6061,
            "rev1_petgcf_ortho_y": b_petg,
        },
        "thread_kf_sensitivity_sweep": kf_sweep,
        "model_c_thinwall_counterfactual": {
            "lame_area_equiv_mpa": {k: round(v, 4) for k, v in lame_thin.items()},
            "fea_c3d20r": c_thin,
        },
        "fatigue_r0_pulsating": {
            "rev2_6061_single_bore_pwh": fat_single_wh,
            "rev2_6061_crossbore_pnom_1000n": fat_cross_nom,
            "rev2_6061_crossbore_pwh_5p08mpa": fat_cross_wh,
            "rev2_6061_crossbore_pwh_thread_kf2": fat_cross_wh_thread,
            "rev1_petgcf_interlayer_pwh": fat_petg,
        },
    }

    for target in (Path("proofs/manifold_block_fea_report.json"), Path("portal/proofs/manifold_block_fea_report.json")):
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    print(json.dumps({"pass": all_pass, "checks": checks}, indent=2))
    status = "PASS" if all_pass else "FAIL"
    print(
        f"[MANIFOLD-FEA {status}] Engine=native_calculix_ccx_c3d20r | "
        f"ModelA C3D20R: {a_results['a_coarse']['bore_max_vm_mpa']:.3f} -> "
        f"{a_results['a_medium']['bore_max_vm_mpa']:.3f} -> {sig_vm_a:.3f} MPa "
        f"(Lame={lame_area['sigma_vm_mpa']:.3f} MPa, err={lame_err_pct:.2f}%, GCI={gci['gci_fine_pct']:.3f}%) | "
        f"ModelB C3D20R: {b_results['b_cross_coarse']['bore_max_vm_mpa']:.2f} -> "
        f"{b_results['b_cross_medium']['bore_max_vm_mpa']:.2f} -> {sig_vm_b:.2f} MPa "
        f"(GCI_B={gci_b['gci_fine_pct']:.3f}%, Kt={kt_cross_eff:.2f}, Yield={fat_cross_wh['yield_sf']:.2f}x, "
        f"Goodman={fat_cross_wh['goodman_sf']:.2f}x, ThreadKf2={fat_cross_wh_thread['goodman_sf']:.2f}x, "
        f"Nom={fat_cross_nom['goodman_sf']:.2f}x) vs PETG-CF syy={petg_syy:.2f} MPa "
        f"(Goodman={fat_petg['goodman_sf']:.2f}x FAIL) | ThinG1/4={c_thin['bore_max_vm_mpa']:.2f} MPa (+{thin_penalty_pct:.1f}%)"
    )
    assert all_pass, f"Manifold block FEA assertions failed: {checks}"


if __name__ == "__main__":
    main()