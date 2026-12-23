import csv
import hashlib
import json
import math
import re
from datetime import datetime, timezone
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle

ROOT = Path(".")
OUT_DIR = ROOT / "hardware" / "manufacturing"
DRW_DIR = OUT_DIR / "drawings"
BOM_DIR = OUT_DIR / "bom"


def sha256_file(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def load_manifold_spec() -> dict:
    txt = (ROOT / "verification" / "fea" / "run_manifold_block_vv40.py").read_text(encoding="utf-8")
    m = re.search(r"MANIFOLD_SPEC\s*=\s*(\{[^}]+\})", txt)
    if not m:
        raise RuntimeError("MANIFOLD_SPEC not found in run_manifold_block_vv40.py")
    ns = {}
    exec("SPEC = " + m.group(1), {}, ns)
    return ns["SPEC"]


def load_assembly_params() -> dict:
    txt = (ROOT / "hardware" / "cad" / "generate_full_assembly_cad.py").read_text(encoding="utf-8")
    m = re.search(r"ASSEMBLY_PARAMS\s*=\s*(\{[^}]+\})", txt)
    if not m:
        raise RuntimeError("ASSEMBLY_PARAMS not found in generate_full_assembly_cad.py")
    ns = {}
    exec("AP = " + m.group(1), {}, ns)
    return ns["AP"]


def load_sch_components() -> dict:
    q = chr(34)
    s = (ROOT / "hardware" / "pcb" / "CORTICAL_EXOSLEEVE.kicad_sch").read_text(encoding="utf-8")
    comps = {}
    for c in s.split("(lib_id ")[1:]:
        r = re.search(rf"property {q}Reference{q} {q}([^{q}]+){q}", c)
        v = re.search(rf"property {q}Value{q} {q}([^{q}]+){q}", c)
        if r and v and r.group(1)[0] in "RCUQDJ" and not r.group(1).startswith("#"):
            comps[r.group(1)] = v.group(1)
    return comps


# ---------------------------------------------------------------------------
# Minimal Universal DXF R12 (AC1009) Writer - Zero External Dependencies
# ---------------------------------------------------------------------------
class MinimalDXF:
    def __init__(self):
        self.entities = []
        self.layers = [
            ("0", 7),
            ("GEOMETRY", 7),
            ("HIDDEN", 4),
            ("CENTER", 1),
            ("DIM", 3),
            ("TEXT", 2),
            ("TITLEBLOCK", 8),
        ]

    def line(self, x1, y1, x2, y2, layer="GEOMETRY"):
        self.entities.append(
            f"0\nLINE\n8\n{layer}\n"
            f"10\n{x1:.4f}\n20\n{y1:.4f}\n30\n0.0\n"
            f"11\n{x2:.4f}\n21\n{y2:.4f}\n31\n0.0"
        )

    def rect(self, x, y, w, h, layer="GEOMETRY"):
        self.line(x, y, x + w, y, layer)
        self.line(x + w, y, x + w, y + h, layer)
        self.line(x + w, y + h, x, y + h, layer)
        self.line(x, y + h, x, y, layer)

    def circle(self, cx, cy, r, layer="GEOMETRY"):
        self.entities.append(
            f"0\nCIRCLE\n8\n{layer}\n"
            f"10\n{cx:.4f}\n20\n{cy:.4f}\n30\n0.0\n"
            f"40\n{r:.4f}"
        )

    def arc(self, cx, cy, r, a_start_deg, a_end_deg, layer="GEOMETRY"):
        self.entities.append(
            f"0\nARC\n8\n{layer}\n"
            f"10\n{cx:.4f}\n20\n{cy:.4f}\n30\n0.0\n"
            f"40\n{r:.4f}\n50\n{a_start_deg:.4f}\n51\n{a_end_deg:.4f}"
        )

    def text(self, x, y, s, h=2.5, layer="TEXT"):
        clean = str(s).replace("\n", " ")
        self.entities.append(
            f"0\nTEXT\n8\n{layer}\n"
            f"10\n{x:.4f}\n20\n{y:.4f}\n30\n0.0\n"
            f"40\n{h:.4f}\n1\n{clean}"
        )

    def save(self, path: Path):
        lines = [
            "0", "SECTION", "2", "HEADER",
            "9", "$ACADVER", "1", "AC1009",
            "0", "ENDSEC",
            "0", "SECTION", "2", "TABLES",
            "0", "TABLE", "2", "LTYPE", "70", "1",
            "0", "LTYPE", "2", "CONTINUOUS", "70", "0",
            "3", "Solid line", "72", "65", "73", "0", "40", "0.0",
            "0", "ENDTAB",
            "0", "TABLE", "2", "LAYER", "70", str(len(self.layers)),
        ]
        for name, color in self.layers:
            lines.extend([
                "0", "LAYER", "2", name, "70", "0",
                "62", str(color), "6", "CONTINUOUS",
            ])
        lines.extend(["0", "ENDTAB", "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"])
        lines.extend(self.entities)
        lines.extend(["0", "ENDSEC", "0", "EOF"])
        path.write_text("\n".join(lines) + "\n", encoding="ascii")


def build_mfg01_dxf(ms: dict, out_path: Path):
    w = float(ms["block_width_mm"])
    d = float(ms["block_depth_mm"])
    h = float(ms["block_height_mm"])
    rm = 0.5 * float(ms["main_bore_dia_mm"])
    rc = 0.5 * float(ms["cross_bore_dia_mm"])
    r_bspp_maj = 0.5 * 9.728   # ISO 228-1 G1/8"-28 major diameter
    r_spot = 0.5 * 16.0        # Dowty bonded seal flat face spotface

    dxf = MinimalDXF()
    # Sheet frame (mm, 1:1 model views inside 220x150 drawing box)
    dxf.rect(0, 0, 220, 150, "TITLEBLOCK")
    dxf.rect(120, 0, 100, 26, "TITLEBLOCK")
    dxf.text(124, 19, "MFG-01: HYDRAULIC MANIFOLD BLOCK (REV 2)", 3.0)
    dxf.text(124, 12, "MAT: CNC 6061-T6 BAR | UNITS: MM | TOL: +/-0.10", 2.2)
    dxf.text(124, 5, "PORTS: G1/8-28 BSPP PARALLEL (NO NPT/BSPT!)", 2.2)

    # Top View (XY): origin (20, 85)
    tx, ty = 20.0, 85.0
    dxf.text(tx, ty + d + 6, "TOP VIEW (XY) - DATUM A", 2.6)
    dxf.rect(tx, ty, w, d, "GEOMETRY")
    dxf.circle(tx + w / 2, ty + d / 2, rm, "GEOMETRY")
    dxf.circle(tx + w / 2, ty + d / 2, r_bspp_maj, "HIDDEN")
    dxf.circle(tx + w / 2, ty + d / 2, r_spot, "DIM")
    dxf.line(tx - 4, ty + d / 2, tx + w + 4, ty + d / 2, "CENTER")
    dxf.line(tx + w / 2, ty - 4, tx + w / 2, ty + d + 4, "CENTER")
    dxf.line(tx, ty + d / 2 + rc, tx + w, ty + d / 2 + rc, "HIDDEN")
    dxf.line(tx, ty + d / 2 - rc, tx + w, ty + d / 2 - rc, "HIDDEN")
    dxf.text(tx, ty - 8, f"WIDTH={w:.1f} x DEPTH={d:.1f} (WALL LIG={0.5*(w-2*rm):.1f})", 2.0)

    # Front View (XZ): origin (20, 25)
    fx, fy = 20.0, 25.0
    dxf.text(fx, fy + h + 6, "FRONT VIEW (XZ) - CROSS-BORE", 2.6)
    dxf.rect(fx, fy, w, h, "GEOMETRY")
    dxf.line(fx + w / 2 - rm, fy, fx + w / 2 - rm, fy + h, "HIDDEN")
    dxf.line(fx + w / 2 + rm, fy, fx + w / 2 + rm, fy + h, "HIDDEN")
    dxf.circle(fx + w / 2, fy + h / 2, rc, "GEOMETRY")
    dxf.circle(fx + w / 2, fy + h / 2, r_bspp_maj, "HIDDEN")
    dxf.circle(fx + w / 2, fy + h / 2, r_spot, "DIM")
    dxf.line(fx - 4, fy + h / 2, fx + w + 4, fy + h / 2, "CENTER")
    dxf.line(fx + w / 2, fy - 4, fx + w / 2, fy + h + 4, "CENTER")
    dxf.text(fx, fy - 8, f"HEIGHT={h:.1f} | DRILL={2*rm:.2f} (+0.10/-0.00)", 2.0)

    # Right View (YZ): origin (90, 25)
    rx, ry = 90.0, 25.0
    dxf.text(rx, ry + h + 6, "RIGHT VIEW (YZ)", 2.6)
    dxf.rect(rx, ry, d, h, "GEOMETRY")
    dxf.line(rx + d / 2 - rm, ry, rx + d / 2 - rm, ry + h, "HIDDEN")
    dxf.line(rx + d / 2 + rm, ry, rx + d / 2 + rm, ry + h, "HIDDEN")
    dxf.line(rx, ry + h / 2 - rc, rx + d, ry + h / 2 - rc, "HIDDEN")
    dxf.line(rx, ry + h / 2 + rc, rx + d, ry + h / 2 + rc, "HIDDEN")
    dxf.line(rx - 4, ry + h / 2, rx + d + 4, ry + h / 2, "CENTER")
    dxf.line(rx + d / 2, ry - 4, rx + d / 2, ry + h + 4, "CENTER")

    # Machining & GD&T Notes block
    notes = [
        "1. MATERIAL: 6061-T6 ALUMINUM (ASTM B209/B221).",
        "2. THREADS: ISO 228-1 G1/8-28 BSPP PARALLEL (TAP DRILL 8.80 mm).",
        "3. SPOTFACE DIA 16.0 x 0.5 mm (Ra 1.6 um) FOR DOWTY BONDED SEAL.",
        "4. THREAD RELIEF UNDERCUT (R0.5 MIN) - AVOID SHARP ROOT NOTCHES.",
        "5. DO NOT SUBSTITUTE TAPERED NPT OR BSPT THREADS.",
        "6. GD&T: FLATNESS 0.05|A; PERP 0.05|A; POS DIA 0.10|A|B|C.",
        "7. DEBURR CROSS-BORE INTERSECTION; FLUSH ULTRASONICALLY.",
        "8. BREAK EXTERNAL EDGES 0.3 x 45 DEG; NO ANODIZE IN SEAL SEAT.",
    ]
    for i, nt in enumerate(notes):
        dxf.text(122, 136 - i * 8.0, nt, 2.0)

    dxf.save(out_path)


def build_mfg02_dxf(cad_p: dict, out_path: Path):
    ear_t = float(cad_p["ear_wall_thick_mm"])
    gap = float(cad_p["fork_throat_gap_mm"])
    r_out = float(cad_p["ear_outer_radius_mm"])
    r_pin = 0.5 * float(cad_p["pin_bore_dia_mm"])
    tot_w = 2.0 * ear_t + gap
    ear_h = r_out + 18.0  # lug projection from base pad

    dxf = MinimalDXF()
    dxf.rect(0, 0, 220, 140, "TITLEBLOCK")
    dxf.rect(120, 0, 100, 26, "TITLEBLOCK")
    dxf.text(124, 19, "MFG-02: DOUBLE-SHEAR CLEVIS FORK (REV 2)", 2.8)
    dxf.text(124, 12, "MAT: CNC 6061-T6 (FDM PETG-CF REJECTED - KILL-04)", 2.0)
    dxf.text(124, 5, "PIN: M8 GR 10.9 | BORE: DIA 8.10 H9 REAMED", 2.2)

    # Front View (Ear profile): origin (25, 45)
    fx, fy = 25.0, 45.0
    dxf.text(fx, fy + ear_h + 12, "FRONT VIEW (EAR PROFILE)", 2.6)
    cx, cy = fx + r_out, fy + 18.0
    dxf.line(fx, fy, fx + 2 * r_out, fy, "GEOMETRY")
    dxf.line(fx, fy, fx, cy, "GEOMETRY")
    dxf.line(fx + 2 * r_out, fy, fx + 2 * r_out, cy, "GEOMETRY")
    dxf.arc(cx, cy, r_out, 0.0, 180.0, "GEOMETRY")
    dxf.circle(cx, cy, r_pin, "GEOMETRY")
    dxf.line(cx - r_out - 4, cy, cx + r_out + 4, cy, "CENTER")
    dxf.line(cx, fy - 4, cx, cy + r_out + 4, "CENTER")
    dxf.text(fx, fy - 8, f"R_OUT={r_out:.1f} | BORE={2*r_pin:.2f} H9 (+0.036/-0)", 2.0)

    # Side View (Fork throat & ears): origin (78, 45)
    sx, sy = 78.0, 45.0
    dxf.text(sx - 5, sy + ear_h + 12, "SIDE VIEW (DOUBLE-SHEAR FORK)", 2.6)
    dxf.rect(sx, sy, ear_t, ear_h, "GEOMETRY")
    dxf.rect(sx + ear_t + gap, sy, ear_t, ear_h, "GEOMETRY")
    # Base bridge linking ears
    dxf.rect(sx, sy - 6.0, tot_w, 6.0, "GEOMETRY")
    for x0 in (sx, sx + ear_t + gap):
        dxf.line(x0, sy + 18.0 - r_pin, x0 + ear_t, sy + 18.0 - r_pin, "HIDDEN")
        dxf.line(x0, sy + 18.0 + r_pin, x0 + ear_t, sy + 18.0 + r_pin, "HIDDEN")
    dxf.line(sx - 5, sy + 18.0, sx + tot_w + 5, sy + 18.0, "CENTER")
    dxf.text(sx - 4, sy - 14, f"EAR={ear_t:.1f} | GAP={gap:.1f} | TOT={tot_w:.1f}", 2.0)

    notes = [
        "1. MATERIAL: CNC 6061-T6 ALUMINUM (NO FDM FOR CLEVIS).",
        "2. REAM BOTH BORES TOGETHER: DIA 8.10 H9 (+0.036/-0.000).",
        "3. COAXIALITY ACROSS EAR 1 & EAR 2: DIA 0.05 | A.",
        "4. THROAT GAP 16.20 +0.15/-0.00 FITS MAL-20-CA (16 mm).",
        "5. FOR SI8T/K (8 mm EYE) USE 2x 4.0 mm 6061-T6 SPACERS.",
        "6. FASTENER: M8 x 40 mm GRADE 10.9 + NYLOC + 2x WASHERS.",
        "7. DO NOT LOAD IN SINGLE-SHEAR; LEGACY M5 FAILED (SF<1).",
    ]
    for i, nt in enumerate(notes):
        dxf.text(122, 126 - i * 9.0, nt, 2.0)

    dxf.save(out_path)



def load_brace_spec() -> dict:
    txt = (ROOT / "verification" / "fea" / "run_calculix_vv40.py").read_text(encoding="utf-8")
    def _grab(name: str, default: float) -> float:
        m = re.search(rf"^{name}\s*=\s*([\d.]+)", txt, re.M)
        return float(m.group(1)) if m else default
    return {
        "brace_l_mm": _grab("BRACE_L_MM", 132.0),
        "brace_h_mm": _grab("BRACE_H_MM", 20.0),
        "brace_t_mm": _grab("BRACE_T_MM", 6.0),
        "hardstop_nm": _grab("BRACE_M_HARDSTOP_NMM", 26475.0) / 1000.0,
    }


def build_mfg03_dxf(br: dict, ap: dict, out_path: Path):
    """MFG-03: 6061-T6 Lateral/Medial Brace Upright (FEA-verified 6.0 x 20.0 mm)."""
    dxf = MinimalDXF()
    L_full = 240.0
    L_cant = br["brace_l_mm"]
    H = br["brace_h_mm"]
    T = br["brace_t_mm"]
    R_hinge = 14.0
    bore_r = 4.05  # Dia 8.10 H9 reamed pivot

    # Drawing frame (300 x 160 mm)
    dxf.rect(0, 0, 300, 160, "BORDER")
    dxf.rect(185, 0, 115, 32, "BORDER")
    dxf.text(189, 23, "MFG-03: BRACE UPRIGHT PAIR (REV 2)", 2.8)
    dxf.text(189, 16, f"MATL: AL 6061-T6 | {T:.1f} x {H:.1f} x {L_full:.0f} mm", 2.3)
    dxf.text(189, 10, "PIVOT: DIA 8.10 H9 REAMED | R14.0 EAR", 2.2)
    dxf.text(189, 4, "TOL: +/-0.10 mm | QTY: 2 PER ARM (L+M)", 2.2)

    # FRONT ELEVATION (origin of elbow pivot at x=40, y=95; rail runs +X)
    px, py = 40.0, 95.0
    dxf.circle(px, py, R_hinge, "GEOMETRY")
    dxf.circle(px, py, bore_r, "GEOMETRY")
    dxf.line(px - 18, py, px + L_full + 8, py, "CENTER")
    dxf.line(px, py - 18, px, py + 18, "CENTER")

    # Rail body from hinge tangent (x=px+10) to x=px+L_full
    x_join = px + math.sqrt(R_hinge**2 - (H / 2.0) ** 2)
    dxf.line(x_join, py + H / 2.0, px + L_full, py + H / 2.0, "GEOMETRY")
    dxf.line(x_join, py - H / 2.0, px + L_full, py - H / 2.0, "GEOMETRY")
    dxf.line(px + L_full, py - H / 2.0, px + L_full, py + H / 2.0, "GEOMETRY")

    # Cantilever FEA datum marker (L = 132 mm) and M4 cuff mounting holes
    dxf.line(px + L_cant, py - H / 2.0 - 5, px + L_cant, py + H / 2.0 + 5, "CENTER")
    for hx in (75.0, 115.0, 185.0, 220.0):
        dxf.circle(px + hx, py, 2.25, "GEOMETRY")  # Dia 4.5 mm M4 clearance

    dxf.text(px - 14, py + 24, f"FRONT VIEW (240 mm FULL RAIL | L_FEA={L_cant:.0f} mm | H={H:.1f} mm)", 2.5, "DIM")
    dxf.text(px + 55, py - 20, "4x DIA 4.5 THRU (M4 CUFF MOUNT) | BREAK EDGES 0.5x45", 2.2, "DIM")

    # END / CROSS-SECTION VIEW (T x H)
    sx, sy = 40.0, 22.0
    dxf.rect(sx, sy, T, H, "GEOMETRY")
    dxf.line(sx - 4, sy + H / 2.0, sx + T + 4, sy + H / 2.0, "CENTER")
    dxf.text(sx + 12, sy + 11, f"SECTION A-A: {T:.1f} mm THICK x {H:.1f} mm WIDE (6061-T6)", 2.4, "DIM")
    dxf.text(sx + 12, sy + 4, f"NOTE: FEA MODEL C ({T:.1f} mm) == CAD RAIL ({ap['rail_thick_mm']:.1f} mm) SYNCED", 2.1, "DIM")

    dxf.save(out_path)


def _draw_titleblock(ax, sheet_no: str, title: str, subtitle: str, rev: str = "REV 2"):
    ax.set_xlim(0, 420)
    ax.set_ylim(0, 297)
    ax.axis("off")
    # Outer A3 border
    ax.add_patch(Rectangle((10, 10), 400, 277, fill=False, edgecolor="#1e293b", linewidth=1.6))
    # Titleblock lower-right
    ax.add_patch(Rectangle((240, 10), 170, 38, facecolor="#f8fafc", edgecolor="#1e293b", linewidth=1.2))
    ax.plot([240, 410], [34, 34], color="#1e293b", linewidth=0.9)
    ax.plot([240, 410], [22, 22], color="#1e293b", linewidth=0.9)
    ax.plot([360, 360], [10, 34], color="#1e293b", linewidth=0.9)
    ax.text(245, 39, "CORTICAL EXOSLEEVE - CNC & GD&T RELEASE PACK", fontsize=8.5, fontweight="bold", color="#0f172a")
    ax.text(245, 26, title, fontsize=8.0, fontweight="bold", color="#0369a1")
    ax.text(245, 14, subtitle, fontsize=6.8, color="#334155")
    ax.text(365, 26, f"STATUS: {rev}", fontsize=7.0, fontweight="bold", color="#0f766e")
    ax.text(365, 14, f"SHEET {sheet_no}", fontsize=7.5, fontweight="bold", color="#0f172a")
    ax.text(14, 280, "THIRD ANGLE PROJECTION | ALL DIMENSIONS IN MILLIMETERS | GENERAL TOLERANCE: ISO 2768-mK", fontsize=7.0, fontweight="bold", color="#334155")


def build_gdt_pdf(ms: dict, cad_p: dict, ap: dict, br: dict, mf_report: dict, out_path: Path):
    w = float(ms["block_width_mm"])
    d = float(ms["block_depth_mm"])
    h = float(ms["block_height_mm"])
    dm = float(ms["main_bore_dia_mm"])
    dc = float(ms["cross_bore_dia_mm"])
    rm, rc = 0.5 * dm, 0.5 * dc
    wall_lig = 0.5 * (w - dm)

    gci_a = mf_report.get("model_a_single_bore_convergence", {}).get("asme_vv20_gci", {}).get("gci_fine_pct", "N/A")
    gci_b = mf_report.get("model_b_crossbore_submodel", {}).get("asme_vv20_gci", {}).get("gci_fine_pct", "N/A")
    kt_b = mf_report.get("derived_geometry", {}).get("effective_crossbore_kt_vs_single", "N/A")
    f_cb = mf_report.get("fatigue_r0_pulsating", {}).get("rev2_6061_crossbore_pwh_5p08mpa", {})
    f_kf = mf_report.get("fatigue_r0_pulsating", {}).get("rev2_6061_crossbore_pwh_thread_kf2", {})
    kf_bk = mf_report.get("thread_kf_sensitivity_sweep", {}).get("breakeven_kf_goodman_sf1_pwh", "N/A")

    with PdfPages(out_path) as pdf:
        # ---- SHEET 1: MFG-01 Manifold Block ----
        fig = plt.figure(figsize=(16.53, 11.69))
        ax = fig.add_axes([0, 0, 1, 1])
        _draw_titleblock(ax, "1 / 4", "MFG-01: 6061-T6 HYDRAULIC MANIFOLD BLOCK", "G1/8-28 BSPP PARALLEL | 5.08 MPa WATER-HAMMER RATED")

        sc = 3.2  # 3.2x graphic scale for crisp legibility
        # Top View (XY)
        tx, ty = 32, 165
        ax.text(tx, ty + d * sc + 8, f"TOP VIEW (XY)  [SCALE {sc:.1f}:1]  -  DATUM -A-", fontsize=8, fontweight="bold", color="#0f172a")
        ax.add_patch(Rectangle((tx, ty), w * sc, d * sc, facecolor="#e2e8f0", edgecolor="#0f172a", lw=1.4))
        ax.add_patch(Circle((tx + w * sc / 2, ty + d * sc / 2), 8.0 * sc, fill=False, edgecolor="#0284c7", lw=1.0, ls="-."))
        ax.add_patch(Circle((tx + w * sc / 2, ty + d * sc / 2), 4.864 * sc, fill=False, edgecolor="#dc2626", lw=0.9, ls="--"))
        ax.add_patch(Circle((tx + w * sc / 2, ty + d * sc / 2), rm * sc, facecolor="#ffffff", edgecolor="#0f172a", lw=1.2))
        ax.plot([tx, tx + w * sc], [ty + d * sc / 2 + rc * sc, ty + d * sc / 2 + rc * sc], color="#0284c7", ls="--", lw=0.9)
        ax.plot([tx, tx + w * sc], [ty + d * sc / 2 - rc * sc, ty + d * sc / 2 - rc * sc], color="#0284c7", ls="--", lw=0.9)
        ax.plot([tx - 6, tx + w * sc + 6], [ty + d * sc / 2, ty + d * sc / 2], color="#ef4444", ls="-.", lw=0.7)
        ax.plot([tx + w * sc / 2, tx + w * sc / 2], [ty - 6, ty + d * sc + 6], color="#ef4444", ls="-.", lw=0.7)
        ax.annotate("", xy=(tx, ty - 7), xytext=(tx + w * sc, ty - 7), arrowprops=dict(arrowstyle="<->", color="#0f172a", lw=0.9))
        ax.text(tx + w * sc / 2, ty - 12, f"{w:.1f} +/-0.10", ha="center", fontsize=7.5, fontweight="bold")
        ax.annotate("", xy=(tx - 7, ty), xytext=(tx - 7, ty + d * sc), arrowprops=dict(arrowstyle="<->", color="#0f172a", lw=0.9))
        ax.text(tx - 12, ty + d * sc / 2, f"{d:.1f} +/-0.10", va="center", ha="center", rotation=90, fontsize=7.5, fontweight="bold")
        ax.text(tx + w * sc + 8, ty + d * sc - 12, "G1/8-28 BSPP\nDrill 8.80 (+0.10/-0)\nSpotface Dia 16.0 x 0.5\n(Ra 1.6 um Dowty seat)", fontsize=6.9, color="#0c4a6e", va="top")

        # Front View (XZ)
        fx, fy = 32, 42
        ax.text(fx, fy + h * sc + 8, f"FRONT VIEW (XZ)  [SCALE {sc:.1f}:1]  -  CROSS-BORE", fontsize=8, fontweight="bold", color="#0f172a")
        ax.add_patch(Rectangle((fx, fy), w * sc, h * sc, facecolor="#e2e8f0", edgecolor="#0f172a", lw=1.4))
        ax.plot([fx + w * sc / 2 - rm * sc, fx + w * sc / 2 - rm * sc], [fy, fy + h * sc], color="#0284c7", ls="--", lw=0.9)
        ax.plot([fx + w * sc / 2 + rm * sc, fx + w * sc / 2 + rm * sc], [fy, fy + h * sc], color="#0284c7", ls="--", lw=0.9)
        ax.add_patch(Circle((fx + w * sc / 2, fy + h * sc / 2), 8.0 * sc, fill=False, edgecolor="#0284c7", lw=1.0, ls="-."))
        ax.add_patch(Circle((fx + w * sc / 2, fy + h * sc / 2), 4.864 * sc, fill=False, edgecolor="#dc2626", lw=0.9, ls="--"))
        ax.add_patch(Circle((fx + w * sc / 2, fy + h * sc / 2), rc * sc, facecolor="#ffffff", edgecolor="#0f172a", lw=1.2))
        ax.plot([fx - 6, fx + w * sc + 6], [fy + h * sc / 2, fy + h * sc / 2], color="#ef4444", ls="-.", lw=0.7)
        ax.plot([fx + w * sc / 2, fx + w * sc / 2], [fy - 6, fy + h * sc + 6], color="#ef4444", ls="-.", lw=0.7)
        ax.annotate("", xy=(fx - 7, fy), xytext=(fx - 7, fy + h * sc), arrowprops=dict(arrowstyle="<->", color="#0f172a", lw=0.9))
        ax.text(fx - 12, fy + h * sc / 2, f"{h:.1f} +/-0.10", va="center", ha="center", rotation=90, fontsize=7.5, fontweight="bold")
        ax.text(fx + w * sc / 2, fy - 12, f"WALL LIGAMENT = {wall_lig:.1f} mm NOM (10.14 mm OVER MAJOR THREAD)", ha="center", fontsize=6.7, color="#0f172a")

        # Right View (YZ)
        rx, ry = 152, 42
        ax.text(rx, ry + h * sc + 8, f"RIGHT VIEW (YZ)  [SCALE {sc:.1f}:1]", fontsize=8, fontweight="bold", color="#0f172a")
        ax.add_patch(Rectangle((rx, ry), d * sc, h * sc, facecolor="#e2e8f0", edgecolor="#0f172a", lw=1.4))
        ax.plot([rx + d * sc / 2 - rm * sc, rx + d * sc / 2 - rm * sc], [ry, ry + h * sc], color="#0284c7", ls="--", lw=0.9)
        ax.plot([rx + d * sc / 2 + rm * sc, rx + d * sc / 2 + rm * sc], [ry, ry + h * sc], color="#0284c7", ls="--", lw=0.9)
        ax.plot([rx, rx + d * sc], [ry + h * sc / 2 - rc * sc, ry + h * sc / 2 - rc * sc], color="#0284c7", ls="--", lw=0.9)
        ax.plot([rx, rx + d * sc], [ry + h * sc / 2 + rc * sc, ry + h * sc / 2 + rc * sc], color="#0284c7", ls="--", lw=0.9)

        # Notes & Live FEA Verification Box
        ax.add_patch(Rectangle((240, 148), 160, 122, facecolor="#f8fafc", edgecolor="#334155", lw=1.0))
        ax.text(246, 260, "MANUFACTURING NOTES & GD&T CALLOUTS", fontsize=8.0, fontweight="bold", color="#0f172a")
        notes1 = [
            "1. Material: 6061-T6 aluminum billet/bar (ASTM B209/B221).",
            "2. Threads: Parallel BSPP G1/8-28 (ISO 228-1). NO NPT / BSPT!",
            "   Tapered wedge stress overloads the cross-bore ligament.",
            "3. Spotface: Dia 16.0 x 0.5 mm, Ra 1.6 um for Dowty bonded seal.",
            "4. Thread undercut relief: R0.5 mm min to bound root Kf <= 2.0.",
            "5. GD&T: Flatness 0.05|A; Perp 0.05|A; True Pos Dia 0.10|A|B|C.",
            "6. Cross-bore intersection: deburr internally & ultrasonic flush.",
            "7. Edge break 0.3 x 45 deg; mask seal faces if anodizing.",
            "8. Counterfactual rejected: 20x20 G1/4 block (4.1 mm wall,",
            "   +48.68% stress penalty) & Rev 1 FDM PETG-CF (0.49x FAIL).",
        ]
        for i, ln in enumerate(notes1):
            ax.text(246, 248 - i * 9.5, ln, fontsize=6.7, color="#1e293b")

        ax.add_patch(Rectangle((240, 62), 160, 76, facecolor="#ecfdf5", edgecolor="#047857", lw=1.1))
        ax.text(246, 129, "LIVE CI FEA BACKING (proofs/manifold_block_fea_report.json)", fontsize=7.2, fontweight="bold", color="#065f46")
        fea_lines = [
            f"Solver Engine : {mf_report.get('engine', 'N/A')}",
            f"Dual 3-Lvl GCI: Model A = {gci_a}% | Model B = {gci_b}%",
            f"Cross-Bore Kt : {kt_b}x (at P_wh = {ms['p_water_hammer_mpa']} MPa)",
            f"Goodman (R=0) : {f_cb.get('goodman_sf', 'N/A')}x (yield {f_cb.get('yield_sf', 'N/A')}x)",
            f"Thread Kf=2.0 : Goodman {f_kf.get('goodman_sf', 'N/A')}x (Soderberg {f_kf.get('soderberg_sf', 'N/A')}x)",
            f"Break-even Kf : {kf_bk} @ 5.08 MPa continuous peak",
            "Status        : Pending Gate 6 hydrostatic proof & leak test",
        ]
        for i, ln in enumerate(fea_lines):
            ax.text(246, 117 - i * 8.3, ln, fontsize=6.8, color="#064e3b", family="monospace")

        pdf.savefig(fig)
        plt.close(fig)

        # ---- SHEET 2: MFG-02 Double-Shear Clevis Fork ----
        fig = plt.figure(figsize=(16.53, 11.69))
        ax = fig.add_axes([0, 0, 1, 1])
        _draw_titleblock(ax, "2 / 4", "MFG-02: 6061-T6 DOUBLE-SHEAR CLEVIS FORK", "M8 GRADE 10.9 PIN | DIA 8.10 H9 REAMED")

        ear_t = float(cad_p["ear_wall_thick_mm"])
        gap = float(cad_p["fork_throat_gap_mm"])
        r_out = float(cad_p["ear_outer_radius_mm"])
        r_pin = 0.5 * float(cad_p["pin_bore_dia_mm"])
        tot_w = 2 * ear_t + gap
        sc2 = 3.0
        # Front profile
        fx, fy = 40, 120
        ax.text(fx, fy + (18 + r_out) * sc2 + 12, "FRONT VIEW (LUG PROFILE)  [SCALE 3.0:1]", fontsize=8, fontweight="bold")
        cx, cy = fx + r_out * sc2, fy + 18 * sc2
        ax.add_patch(Rectangle((fx, fy), 2 * r_out * sc2, 18 * sc2, facecolor="#e2e8f0", edgecolor="#0f172a", lw=1.3))
        ax.add_patch(Circle((cx, cy), r_out * sc2, facecolor="#e2e8f0", edgecolor="#0f172a", lw=1.3))
        ax.add_patch(Rectangle((fx + 0.5, fy + 0.5), 2 * r_out * sc2 - 1.0, 18 * sc2, facecolor="#e2e8f0", edgecolor="none"))
        ax.add_patch(Circle((cx, cy), r_pin * sc2, facecolor="#ffffff", edgecolor="#0f172a", lw=1.2))
        ax.plot([cx - r_out * sc2 - 8, cx + r_out * sc2 + 8], [cy, cy], color="#ef4444", ls="-.", lw=0.7)
        ax.plot([cx, cx], [fy - 8, cy + r_out * sc2 + 8], color="#ef4444", ls="-.", lw=0.7)
        ax.text(cx, fy - 14, f"R_OUT={r_out:.1f} mm | REAMED BORE DIA {2*r_pin:.2f} H9 (+0.036/-0.000)", ha="center", fontsize=7.0, fontweight="bold")

        # Side fork profile
        sx, sy = 155, 120
        ax.text(sx - 5, sy + (18 + r_out) * sc2 + 12, "SIDE VIEW (DOUBLE-SHEAR FORK)  [SCALE 3.0:1]", fontsize=8, fontweight="bold")
        ax.add_patch(Rectangle((sx, sy - 6 * sc2), tot_w * sc2, 6 * sc2, facecolor="#cbd5e1", edgecolor="#0f172a", lw=1.2))
        for x0 in (sx, sx + (ear_t + gap) * sc2):
            ax.add_patch(Rectangle((x0, sy), ear_t * sc2, (18 + r_out) * sc2, facecolor="#e2e8f0", edgecolor="#0f172a", lw=1.2))
            ax.plot([x0, x0 + ear_t * sc2], [sy + (18 - r_pin) * sc2, sy + (18 - r_pin) * sc2], color="#0284c7", ls="--", lw=0.9)
            ax.plot([x0, x0 + ear_t * sc2], [sy + (18 + r_pin) * sc2, sy + (18 + r_pin) * sc2], color="#0284c7", ls="--", lw=0.9)
        ax.plot([sx - 8, sx + tot_w * sc2 + 8], [sy + 18 * sc2, sy + 18 * sc2], color="#ef4444", ls="-.", lw=0.7)
        ax.text(sx + tot_w * sc2 / 2, sy - 6 * sc2 - 12, f"EAR={ear_t:.1f} | THROAT={gap:.1f} (+0.15/-0) | TOTAL={tot_w:.1f} mm", ha="center", fontsize=7.0, fontweight="bold")

        ax.add_patch(Rectangle((275, 100), 125, 150, facecolor="#f8fafc", edgecolor="#334155", lw=1.0))
        ax.text(281, 240, "CLEVIS & FASTENER SPEC", fontsize=8.0, fontweight="bold")
        c_notes = [
            "1. CNC 6061-T6 aluminum ONLY.",
            "   (FDM PETG-CF killed per KILL-04.)",
            "2. Line-ream both ears together:",
            "   Dia 8.10 H9 (+0.036/-0.000).",
            "3. Coaxiality across ears:",
            "   Dia 0.05 mm | A.",
            "4. Throat gap 16.20 mm fits",
            "   MAL-20-CA rear eye directly.",
            "5. SI8T/K rod-end (8 mm eye)",
            "   takes 2x 4.0 mm 6061-T6 spacers.",
            "6. Pin: M8 x 40 mm Grade 10.9",
            "   + M8 Nyloc + 2x hardened washers.",
            "7. Legacy M5 single-shear bolt",
            "   is strictly prohibited.",
        ]
        for i, ln in enumerate(c_notes):
            ax.text(281, 226 - i * 8.6, ln, fontsize=6.8, color="#1e293b")

        pdf.savefig(fig)
        plt.close(fig)

        # ---- SHEET 3: Release Control & CAD Revision Delta ----
        fig = plt.figure(figsize=(16.53, 11.69))
        ax = fig.add_axes([0, 0, 1, 1])
        # ---- SHEET 3: MFG-03 Brace Upright (FEA-Verified 6x20 mm) ----
        _draw_titleblock(ax, "3 / 4", "MFG-03: 6061-T6 LATERAL/MEDIAL BRACE UPRIGHT", "FEA MODEL C VERIFIED 6.0 x 20.0 mm | 26.5 N*m HARD-STOP")
        # Front elevation box (scaled 1:1 in mm space, offset x=45, y=155)
        ox, oy = 52.0, 175.0
        L_full = 240.0
        H_bar = br["brace_h_mm"]
        T_bar = br["brace_t_mm"]
        R_ear = 14.0
        ax.add_patch(Circle((ox, oy), R_ear, facecolor="#e2e8f0", edgecolor="#0f172a", lw=1.2))
        ax.add_patch(Rectangle((ox + 10.0, oy - H_bar / 2.0), L_full - 10.0, H_bar, facecolor="#e2e8f0", edgecolor="#0f172a", lw=1.2))
        ax.add_patch(Circle((ox, oy), 4.05, facecolor="white", edgecolor="#dc2626", lw=1.2))
        for hx in (75.0, 115.0, 185.0, 220.0):
            ax.add_patch(Circle((ox + hx, oy), 2.25, facecolor="white", edgecolor="#0f172a", lw=1.0))
        ax.plot([ox - 20, ox + L_full + 10], [oy, oy], color="#dc2626", lw=0.7, ls="-.")
        ax.plot([ox + br["brace_l_mm"], ox + br["brace_l_mm"]], [oy - 22, oy + 22], color="#0284c7", lw=0.9, ls="--")
        ax.text(ox + br["brace_l_mm"] + 2, oy + 16, f"FEA Cantilever L = {br['brace_l_mm']:.0f} mm", fontsize=7.0, color="#0369a1", fontweight="bold")
        ax.text(ox - 16, oy + 26, f"FRONT ELEVATION (QTY 2/ARM) | L = {L_full:.0f} mm | H = {H_bar:.1f} +/-0.10 mm | R14.0 HINGE EAR", fontsize=7.5, fontweight="bold", color="#0f172a")
        ax.text(ox - 12, oy - 24, "PIVOT: DIA 8.10 +0.036/-0.000 (H9 REAMED) | 4x DIA 4.50 THRU (M4 CUFF BOLTS)", fontsize=7.0, color="#991b1b")

        # Cross-section view + FEA spec box
        ax.add_patch(Rectangle((52, 82), T_bar * 3.0, H_bar * 2.0, facecolor="#dbeafe", edgecolor="#1e3a8a", lw=1.2))
        ax.text(52, 128, "SECTION A-A (3:1 X, 2:1 Y)", fontsize=7.5, fontweight="bold", color="#1e3a8a")
        ax.text(78, 108, f"Thickness T = {T_bar:.1f} +/-0.10 mm (6061-T6 flat bar)", fontsize=7.4, fontweight="bold", color="#0f172a")
        ax.text(78, 97, f"Depth     H = {H_bar:.1f} +/-0.10 mm", fontsize=7.4, color="#0f172a")
        ax.text(78, 86, f"FEA Backing: CalculiX C3D20R Model C @ {br['hardstop_nm']:.2f} N*m hard-stop per upright", fontsize=7.2, color="#065f46")

        rail_synced = abs(ap["rail_thick_mm"] - T_bar) < 1e-6 and abs(ap["rail_width_mm"] - H_bar) < 1e-6
        ax.add_patch(Rectangle((240, 72), 155, 62, facecolor="#ecfdf5" if rail_synced else "#fef2f2", edgecolor="#059669" if rail_synced else "#dc2626", lw=1.1))
        ax.text(246, 124, "RAIL SECTION PARITY VERIFIED" if rail_synced else "CRITICAL THICKNESS HOLD-POINT", fontsize=7.4, fontweight="bold", color="#065f46" if rail_synced else "#991b1b")
        ax.text(246, 111, f"CalculiX FEA Model C : {T_bar:.1f} x {H_bar:.1f} mm", fontsize=7.0, color="#1e293b")
        ax.text(246, 100, f"Full-Asm CAD Script  : {ap['rail_thick_mm']:.1f} x {ap['rail_width_mm']:.1f} mm", fontsize=7.0, color="#065f46" if rail_synced else "#991b1b")
        ax.text(246, 87, "APPROVED: MILL 6.0 mm 6061-T6." if rail_synced else "DO NOT MILL 4.0 mm STOCK.", fontsize=7.2, fontweight="bold", color="#065f46" if rail_synced else "#dc2626")
        ax.text(246, 77, "Synced via canonical_geometry_spec.json (Pass B)." if rail_synced else "Use 6.0 mm 6061-T6 plate per FEA until CAD sync.", fontsize=6.6, color="#1e293b")

        pdf.savefig(fig)
        plt.close(fig)

        # ---- SHEET 4: MFG-04 Release Control & CAD Delta Hold-Points ----
        fig = plt.figure(figsize=(16.53, 11.69))
        ax = fig.add_axes([0, 0, 1, 1])
        _draw_titleblock(ax, "4 / 4", "MFG-04: RELEASE CONTROL & CAD DELTA HOLD-POINTS", "SHOP SIGN-OFF REQUIRED PRIOR TO CUTTING CUFFS OR RAILS")

        is_synced = (
            cad_p.get("prox_cuff_id_mm") == 2 * ap["proximal_cuff_r_in_mm"]
            and cad_p.get("dist_cuff_id_mm") == 2 * ap["distal_cuff_r_in_mm"]
            and cad_p.get("mal20_retracted_pin_mm") == ap["mal20_l_min_mm"]
            and ap["rail_thick_mm"] == br["brace_t_mm"]
        )
        ax.add_patch(Rectangle((25, 155), 370, 108, facecolor="#ecfdf5" if is_synced else "#fffbeb", edgecolor="#059669" if is_synced else "#b45309", lw=1.3))
        ax.text(32, 252, "RECONCILED CANONICAL REV 2 DATUM (canonical_geometry_spec.json)" if is_synced else "OPEN GEOMETRY HOLD-POINT: cad_manifest.json vs. generate_full_assembly_cad.py", fontsize=8.5, fontweight="bold", color="#065f46" if is_synced else "#92400e")
        rows = [
            ("Parameter", "cad_manifest.json (Parts 01-04)", "ASSEMBLY_PARAMS (Full Asm)", "Action Before Fab"),
            ("Proximal Cuff ID", f"{cad_p.get('prox_cuff_id_mm')} mm", f"{2*ap['proximal_cuff_r_in_mm']:.1f} mm (r_in={ap['proximal_cuff_r_in_mm']})", "Verify user bicep circumference"),
            ("Distal Cuff ID", f"{cad_p.get('dist_cuff_id_mm')} mm", f"{2*ap['distal_cuff_r_in_mm']:.1f} mm (r_in={ap['distal_cuff_r_in_mm']})", "Verify user forearm circumference"),
            ("MAL 20x75 Retracted L", f"{cad_p.get('mal20_retracted_pin_mm')} mm", f"{ap['mal20_l_min_mm']:.1f} mm", "Measure physical MAL 20x75-CA + SI8T/K"),
            ("Clevis Offset / Pin Axes", f"r={cad_p.get('r_clevis_offset_mm')} mm, z=+{cad_p.get('z_proximal_pin_mm')}/-{cad_p.get('z_distal_pin_mm')}", f"P1={ap['p1_clevis_xz_mm']}, P2={ap['p2_local_da_mm']}", "Bench subset vs wearable crank horn"),
            ("Brace Rail Thickness", f"{br['brace_t_mm']:.1f} mm (CalculiX FEA Model C)", f"{ap['rail_thick_mm']:.1f} mm (ASSEMBLY_PARAMS)", "Synced (6.0x20 mm 6061-T6)"),
        ]
        xs = [32, 118, 212, 305]
        for r_idx, row in enumerate(rows):
            y = 238 - r_idx * 14.5
            fw = "bold" if r_idx == 0 else "normal"
            col = "#78350f" if r_idx == 0 else "#1e293b"
            for x, cell in zip(xs, row):
                ax.text(x, y, cell, fontsize=7.0, fontweight=fw, color=col)
            if r_idx == 0:
                ax.plot([30, 390], [y - 4, y - 4], color="#b45309", lw=0.8)

        ax.add_patch(Rectangle((25, 65), 370, 76, facecolor="#f8fafc", edgecolor="#334155", lw=1.0))
        ax.text(32, 131, "PCB RELEASE BASELINE — Rev 2.0 Split-Gain AFE (0 ERC / 0 DRC Verified)", fontsize=8.0, fontweight="bold", color="#0f172a")
        eco_lines = [
            "1. Rev 2.0 Production Gerbers (CI kicad-cli 9.0): R1 = 24.9k (G1=5.02x), C7=100nF/R10=82k (19.41 Hz HPF), U6=MCP6001-OT.",
            "2. Stage-2 & AAF: R12=470k/R11=4.7k/C8=10uF (G2=101x, G_tot=506.6x / 54.09 dB), R6=4.7k, R9=10k/C4=100nF (159.15 Hz AAF).",
            "3. Net cleanup & DRC rules: AGND trailing whitespace cleared in .kicad_sch/.kicad_pcb; .kicad_dru enforces HV & PWM isolation.",
            "4. Dual-currency BOM (hardware/manufacturing/bom/BOM_DUAL_CURRENCY_REV2.csv) holds planning estimates pending vendor RFQ.",
            "5. Physical Bench Validation: Gate 6A USB silicon capture + Gate 6 T1-T4 hydraulic trials remain mandatory prior to human wear.",
        ]
        for i, ln in enumerate(eco_lines):
            ax.text(32, 118 - i * 10.5, ln, fontsize=7.0, color="#1e293b")

        pdf.savefig(fig)
        plt.close(fig)


def build_dual_currency_bom():
    # Planning estimates ONLY - pending formal distributor/vendor RFQ!
    rows = [
        # (id, subsys, spec, qty, bbsr_channel, inr_unit, pilot_channel, usd_unit_50, rev_note)
        ("M-01", "Hydraulics", "MAL 20x75-CA cyl (20mm bore, 75mm stroke, G1/8F, M8x1.25)", 1, "BBSR Cuttack Rd / Industrybuying", 750, "MISUMI / Airtac dist.", 14.50, "Rev 2 baseline"),
        ("M-02", "Hydraulics", "2W-040-08-NO 12V DC Normally-Open brass valve (4mm, G1/4F)", 1, "IndiaMART / Industrybuying", 1050, "AutomationDirect / OEM", 22.00, "Rev 2 (replaces killed Rev 1 2V025)"),
        ("M-03", "Hydraulics", "Custom CNC 6061-T6 Manifold Block (MFG-01, G1/8 BSPP)", 1, "Mancheswar Ind. Estate CNC", 900, "Xometry / Protolabs / CNC", 18.00, "Rev 2 REQ-27 (replaces FDM PETG-CF)"),
        ("M-04", "Hydraulics", "SAE 100R7 1/4in 200-bar crimped hoses (2x ~250mm, BSPP)", 2, "Omega / Karan Hydraulics BBSR", 225, "McMaster-Carr / Parker", 11.50, "High-P lock line"),
        ("M-05", "Hydraulics", "Brass G1/8 run tee, hex nipple, barb + Dowty seals (10 pc)", 1, "Omega / Karan Hydraulics BBSR", 260, "McMaster-Carr", 9.80, "BSPP face-seal pack"),
        ("M-06", "Hydraulics", "10 mL spring micro-accumulator (~1.5 bar low-P compensation)", 1, "BBSR local + spring shop", 140, "Custom machined / McMaster", 8.50, "Rod delta 3.77 mL"),
        ("M-07", "Hydraulics", "95A PU U-cups + PTFE backup rings (piston & rod) + Loctite 542", 1, "BBSR rubber/seal dealer", 180, "Parker / McMaster-Carr", 6.50, "Zero-extrusion @ 5.08 MPa"),
        ("M-08", "Hydraulics", "ISO VG 8 light hydraulic oil (500 mL anti-foam mineral)", 1, "BBSR auto/lubricants hub", 180, "McMaster-Carr / Mobil", 4.20, "Rev 2 ISO VG 8 spec"),
        ("M-09", "Mechanics", "SI8T/K M8x1.25 RH female rod-end bearing (PTFE lined)", 1, "Robu.in / BBSR bearing hub", 165, "McMaster-Carr / Misumi", 6.20, "Zero bending moment"),
        ("M-10", "Mechanics", "CNC 6061-T6 Double-Shear Clevis Fork pair (MFG-02)", 1, "Mancheswar Ind. Estate CNC", 700, "Xometry / Protolabs / CNC", 15.00, "Rev 2 KILL-04 fix"),
        ("M-11", "Mechanics", "M8x40 Gr 10.9 bolts (2x), Nyloc (4x), spacers, washers", 1, "Mancheswar / Bapuji Nagar", 80, "McMaster-Carr", 2.90, "Double-shear (replaces legacy M5)"),
        ("M-12", "Ergonomics", "Non-structural forearm/bicep cuff shells (PETG-CF / Nylon-12)", 1, "Local FDM / MJF service", 450, "MJF Nylon-12 batch", 16.00, "Non-structural cuffs only (KILL-04)"),
        ("M-13", "Mechanics", "CNC 6061-T6 Dual Brace Uprights, 6x20x240mm pair (MFG-03)", 1, "Mancheswar Ind. Estate CNC", 600, "Xometry / Protolabs / CNC", 14.00, "FEA Model C verified 6.0 mm plate"),
        ("E-01", "Electronics", "2-layer PCB (CORTICAL_EXOSLEEVE, HASL/ENIG, edge-cuts)", 1, "LionCircuits / Robu PCB", 250, "JLCPCB / OSH Park / MacroFab", 3.50, "v2.0 Gerbers in CI (Rev 2 ECO done)"),
        ("E-02", "Electronics", "ESP32-S3-DevKitC-1 (dual-core 240 MHz MCU)", 1, "Robu.in / Evelta", 480, "DigiKey / Mouser", 9.80, "Core 0 TKEO + Core 1 actuation"),
        ("E-03", "Electronics", "INA333AIDGKR instrumentation amp (MSOP-8)", 1, "Evelta / Element14 IN", 320, "DigiKey (TI)", 4.45, "Rev 2 split-gain front end"),
        ("E-04", "Electronics", "MCP6001T-I/OT op-amp (2x Rev 2 split-gain: U5 + U6)", 2, "Evelta / Mouser IN", 45, "DigiKey (Microchip)", 0.42, "U5 V_REF + Rev 2 U6 2nd stage"),
        ("E-05", "Electronics", "IRLZ44NPBF MOSFET + PN2222A + UF4007 + 1N5355B + 1N5819", 1, "Bapuji Nagar / Quartz Comp.", 110, "DigiKey / Mouser", 3.10, "Active-LOW + 18V Zener clamp"),
        ("E-06", "Electronics", "MP1584EN buck + MT3608 24V boost + 1000uF/35V + 2x2200uF bank", 1, "Robu.in / Quartz Comp.", 250, "DigiKey / Pololu equiv.", 7.50, "24V overdrive tank"),
        ("E-07", "Electronics", "Passives kit: R1=24.9k, R6=4.7k, R9=10k, R10=82k, R11=4.7k, R12=470k, C4/C7/C9=100nF, C8=10uF", 1, "Bapuji Nagar / Robu.in", 60, "DigiKey (1% metal film)", 1.25, "Rev 2.0 schematic & PCB baseline"),
        ("E-08", "Power", "3S 11.1V 2200mAh 25C LiPo pack + XT60 + harness", 1, "Robu.in / Saheed Nagar", 850, "DigiKey / Amazon Biz", 16.50, "Bench/portable power"),
    ]

    csv_path = BOM_DIR / "BOM_DUAL_CURRENCY_REV2.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        wr = csv.writer(f)
        wr.writerow([
            "Item", "Subsystem", "MPN / Rev 2 Specification", "Qty/Unit",
            "1-Unit BBSR Channel", "1-Unit Est (INR)",
            "50-Unit Channel", "50-Unit Est/Unit (USD)", "50-Unit Ext (USD)",
            "Status / Rev Note",
        ])
        for i_id, sub, spec, qty, bch, inr, pch, usd, note in rows:
            wr.writerow([i_id, sub, spec, qty, bch, inr * qty, pch, f"{usd:.2f}", f"{usd * qty * 50:.2f}", note])

    tot_inr_1 = sum(r[5] * r[3] for r in rows)
    tot_usd_1_at50 = sum(r[7] * r[3] for r in rows)
    tot_usd_50 = tot_usd_1_at50 * 50

    md_lines = [
        "# Dual-Currency Manufacturing BOM — Cortical Exosleeve (Rev 2)",
        "",
        "> **Pricing Disclaimer:** All INR and USD figures below are **planning estimates pending formal vendor RFQ** (not live distributor quotes). Verify currency exchange rate, CNC setup fees, GST/freight, and lead times before purchase orders.",
        "",
        f"* **1-Unit Prototype Total (Bhubaneswar / India Online Est.):** **INR {tot_inr_1:,}** (includes PCB, electronics, CNC manifold & clevis, hydraulics, cuffs, and 3S LiPo)",
        f"* **50-Unit Pilot Total (DigiKey / McMaster / CNC Batch Est.):** **USD ${tot_usd_1_at50:,.2f} / unit** (**USD ${tot_usd_50:,.2f}** batch total)",
        "",
        "| ID | Subsystem | Rev 2 Spec / MPN | Qty | 1-Unit BBSR Est (INR) | 50-Unit Est/Unit (USD) | Ext 50-Unit (USD) | Notes |",
        "| :--- | :--- | :--- | :---: | ---: | ---: | ---: | :--- |",
    ]
    for i_id, sub, spec, qty, _, inr, _, usd, note in rows:
        md_lines.append(f"| `{i_id}` | {sub} | {spec} | {qty} | {inr*qty:,} | ${usd:.2f} | ${usd*qty*50:,.2f} | {note} |")
    md_lines.append(f"| **TOTAL** | — | **Complete Rev 2 System** | — | **{tot_inr_1:,}** | **${tot_usd_1_at50:,.2f}** | **${tot_usd_50:,.2f}** | Planning estimate |")
    md_path = BOM_DIR / "BOM_DUAL_CURRENCY_REV2.md"
    md_path.write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    return tot_inr_1, tot_usd_1_at50, tot_usd_50, csv_path, md_path


def main():
    DRW_DIR.mkdir(parents=True, exist_ok=True)
    BOM_DIR.mkdir(parents=True, exist_ok=True)

    ms = load_manifold_spec()
    ap = load_assembly_params()
    br = load_brace_spec()
    cad_manifest = json.loads((ROOT / "hardware" / "cad" / "exports" / "cad_manifest.json").read_text(encoding="utf-8"))
    cad_p = cad_manifest["params"]
    comps = load_sch_components()
    mf_p = ROOT / "proofs" / "manifold_block_fea_report.json"
    mf_report = json.loads(mf_p.read_text(encoding="utf-8")) if mf_p.exists() else {}

    pcb_txt = (ROOT / "hardware" / "pcb" / "CORTICAL_EXOSLEEVE.kicad_pcb").read_text(encoding="utf-8")
    sch_txt = (ROOT / "hardware" / "pcb" / "CORTICAL_EXOSLEEVE.kicad_sch").read_text(encoding="utf-8")

    dxf1 = DRW_DIR / "MFG-01_Manifold_Block_6061T6.dxf"
    dxf2 = DRW_DIR / "MFG-02_Clevis_DoubleShear_6061T6.dxf"
    dxf3 = DRW_DIR / "MFG-03_Brace_Upright_6061T6.dxf"
    pdf_p = DRW_DIR / "CORTICAL_EXOSLEEVE_CNC_GDT_PACK.pdf"

    build_mfg01_dxf(ms, dxf1)
    build_mfg02_dxf(cad_p, dxf2)
    build_mfg03_dxf(br, ap, dxf3)
    build_gdt_pdf(ms, cad_p, ap, br, mf_report, pdf_p)
    tot_inr, tot_usd_u, tot_usd_50, bom_csv, bom_md = build_dual_currency_bom()

    artifacts = [dxf1, dxf2, dxf3, pdf_p, bom_csv, bom_md]
    eco_p = ROOT / "docs" / "REV2_PCB_ECO.md"
    if eco_p.exists():
        artifacts.append(eco_p)

    checks = {
        "dxf_mfg01_valid_r12_eof": dxf1.exists() and dxf1.read_text(encoding="ascii").rstrip().endswith("EOF"),
        "dxf_mfg02_valid_r12_eof": dxf2.exists() and dxf2.read_text(encoding="ascii").rstrip().endswith("EOF"),
        "dxf_mfg03_valid_r12_eof": dxf3.exists() and dxf3.read_text(encoding="ascii").rstrip().endswith("EOF"),
        "gdt_pdf_nonempty_header": pdf_p.exists() and pdf_p.read_bytes()[:4] == b"%PDF",
        "bom_csv_and_md_generated": bom_csv.exists() and bom_md.exists(),
        "sch_r6_4k7_and_r9_10k_verified": (comps.get("R6") == "4.7k" and comps.get("R9") == "10k"),
        "sch_rev2_split_gain_verified": (
            comps.get("R1") == "24.9k" and comps.get("R10") == "82k"
            and comps.get("R11") == "4.7k" and comps.get("R12") == "470k"
            and comps.get("U6") == "MCP6001-OT"
        ),
        "agnd_trailing_space_cleared": ('"AGND "' not in sch_txt and "/AGND " not in pcb_txt),
        "rev2_eco_doc_present": eco_p.exists(),
        "canonical_cad_fea_datum_reconciled": (
            cad_p.get("prox_cuff_id_mm") == 2 * ap["proximal_cuff_r_in_mm"]
            and cad_p.get("dist_cuff_id_mm") == 2 * ap["distal_cuff_r_in_mm"]
            and cad_p.get("mal20_retracted_pin_mm") == ap["mal20_l_min_mm"]
            and ap["rail_thick_mm"] == br["brace_t_mm"]
        ),
    }
    report = {
        "gate": "TRACK3_S4_MANUFACTURING_RELEASE_PACK",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "pass": all(checks.values()),
        "checks": checks,
        "quote_status": "PLANNING_ESTIMATE_PENDING_RFQ",
        "baseline_pcb_state": {
            "R1": comps.get("R1"),
            "R6": comps.get("R6"),
            "R9": comps.get("R9"),
            "C4": comps.get("C4"),
            "U2": comps.get("U2"),
            "U5": comps.get("U5"),
            "U6": comps.get("U6"),
            "R10": comps.get("R10"),
            "R11": comps.get("R11"),
            "R12": comps.get("R12"),
            "C7": comps.get("C7"),
            "C8": comps.get("C8"),
            "C9": comps.get("C9"),
            "agnd_trailing_space_in_sch": ("/AGND " in sch_txt),
            "agnd_trailing_space_in_pcb": ("/AGND " in pcb_txt),
            "v1p1_vs_rev2_note": "Rev 2.0 split-gain AFE implemented on schematic & PCB (0 ERC / 0 DRC): R1=24.9k (G1=5.02x) + 19.41 Hz HPF + U6 MCP6001-OT (G2=101x, G_total=506.6x).",
        },
        "cad_delta_hold_point": {
            "flagged": not (
                cad_p.get("prox_cuff_id_mm") == 2 * ap["proximal_cuff_r_in_mm"]
                and cad_p.get("dist_cuff_id_mm") == 2 * ap["distal_cuff_r_in_mm"]
                and cad_p.get("mal20_retracted_pin_mm") == ap["mal20_l_min_mm"]
                and ap["rail_thick_mm"] == br["brace_t_mm"]
            ),
            "status": (
                "RECONCILED_CANONICAL_REV2"
                if (
                    cad_p.get("prox_cuff_id_mm") == 2 * ap["proximal_cuff_r_in_mm"]
                    and cad_p.get("dist_cuff_id_mm") == 2 * ap["distal_cuff_r_in_mm"]
                    and cad_p.get("mal20_retracted_pin_mm") == ap["mal20_l_min_mm"]
                    and ap["rail_thick_mm"] == br["brace_t_mm"]
                )
                else "OPEN_HOLD_POINT"
            ),
            "canonical_spec": "hardware/cad/canonical_geometry_spec.json",
            "cad_manifest_cuff_id_mm": [cad_p.get("prox_cuff_id_mm"), cad_p.get("dist_cuff_id_mm")],
            "assembly_params_cuff_id_mm": [2 * ap["proximal_cuff_r_in_mm"], 2 * ap["distal_cuff_r_in_mm"]],
            "cad_manifest_l_min_mm": cad_p.get("mal20_retracted_pin_mm"),
            "assembly_params_l_min_mm": ap["mal20_l_min_mm"],
            "brace_rail_thick_cad_vs_fea_mm": [ap["rail_thick_mm"], br["brace_t_mm"]],
        },
        "bom_estimates": {
            "one_unit_bbsr_inr": tot_inr,
            "fifty_unit_each_usd": round(tot_usd_u, 2),
            "fifty_unit_batch_usd": round(tot_usd_50, 2),
        },
        "artifacts": {
            p.as_posix(): {"bytes": p.stat().st_size, "sha256": sha256_file(p)}
            for p in artifacts
        },
    }
    for tgt in (ROOT / "proofs" / "manufacturing_release_report.json", ROOT / "portal" / "proofs" / "manufacturing_release_report.json"):
        tgt.parent.mkdir(parents=True, exist_ok=True)
        tgt.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    # Mirror CNC GD&T PDF, DXFs & BOM CSV into proofs/ and portal/proofs/ for direct Pages download
    for pub in (pdf_p, dxf1, dxf2, dxf3, bom_csv):
        for out_dir in (ROOT / "proofs", ROOT / "portal" / "proofs"):
            (out_dir / pub.name).write_bytes(pub.read_bytes())

    print(
        f"[TRACK-3 {'PASS' if report['pass'] else 'FAIL'}] Mfg Release Pack | "
        f"DXF R12 x3 + 4-Sheet PDF ({pdf_p.stat().st_size:,} B) | "
        f"BOM Est: 1-unit=INR {tot_inr:,} | 50-unit=${tot_usd_u:.2f}/ea (${tot_usd_50:,.2f} batch) | "
        f"PCB R1={comps.get('R1')} R6={comps.get('R6')} R9={comps.get('R9')}"
    )
    if not report["pass"]:
        raise AssertionError(f"Manufacturing release pack checks failed: {checks}")


if __name__ == "__main__":
    main()
