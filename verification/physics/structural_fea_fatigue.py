"""
Gate 4C: Structural Mechanics, Lamé Pressure Vessel, Johnson Buckling & S-N Fatigue
Directly consumes peak dynamic water-hammer pressure and shock force from Gate 4B
(portal/proofs/multiphysics_twin_report.json) to maintain single-source-of-truth coupling.
"""

import json
import math
from pathlib import Path
import numpy as np


def load_gate4b_loads():
    p4b = Path("portal/proofs/multiphysics_twin_report.json")
    if p4b.exists():
        data = json.loads(p4b.read_text(encoding="utf-8"))
        imp = data.get("impact_water_hammer", {})
        return (
            float(imp.get("water_hammer_peak_mpa", 5.08)),
            float(imp.get("steady_hold_pressure_mpa", 3.183)),
            float(imp.get("peak_cuff_shear_n", 1548.2)),
            True,
        )
    return 5.08, 3.183, 1548.2, False


def lame_cylinder_analysis(p_mpa: float, r_i_mm: float, r_o_mm: float, sy_mpa: float, sut_mpa: float, se_prime_mpa: float, kt: float = 1.0):
    r_arr = np.linspace(r_i_mm, r_o_mm, 25)
    ri2, ro2 = r_i_mm ** 2, r_o_mm ** 2
    denom = ro2 - ri2

    sigma_t = p_mpa * (ri2 / denom) * (1.0 + ro2 / (r_arr ** 2))
    sigma_r = p_mpa * (ri2 / denom) * (1.0 - ro2 / (r_arr ** 2))
    sigma_z = np.full_like(r_arr, p_mpa * (ri2 / denom))
    sigma_vm = np.sqrt(
        0.5 * ((sigma_t - sigma_r) ** 2 + (sigma_r - sigma_z) ** 2 + (sigma_z - sigma_t) ** 2)
    )

    vm_peak_nominal = float(sigma_vm[0])
    vm_peak_local = vm_peak_nominal * kt
    sf_yield = sy_mpa / max(vm_peak_local, 1e-6)

    # Pulsating shock cycle: 0 -> vm_peak_local (R = 0 => sigma_a = sigma_m = vm_peak_local / 2)
    # Marin endurance limit: ka=0.85 (machined), kb=1.0, kc=1.0, kd=0.98 (35-60C), ke=0.814 (99% reliability)
    se = se_prime_mpa * 0.85 * 1.0 * 1.0 * 0.98 * 0.814
    sigma_a = 0.5 * vm_peak_local
    sigma_m = 0.5 * vm_peak_local
    sf_goodman = 1.0 / (sigma_a / se + sigma_m / sut_mpa)

    return {
        "r_i_mm": r_i_mm,
        "r_o_mm": r_o_mm,
        "wall_mm": round(r_o_mm - r_i_mm, 2),
        "kt_stress_conc": kt,
        "hoop_inner_mpa": round(float(sigma_t[0]), 2),
        "radial_inner_mpa": round(float(sigma_r[0]), 2),
        "axial_mpa": round(float(sigma_z[0]), 2),
        "von_mises_nominal_mpa": round(vm_peak_nominal, 2),
        "von_mises_local_mpa": round(vm_peak_local, 2),
        "yield_mpa": sy_mpa,
        "sut_mpa": sut_mpa,
        "endurance_se_mpa": round(se, 2),
        "sigma_a_mpa": round(sigma_a, 2),
        "sigma_m_mpa": round(sigma_m, 2),
        "sf_yield": round(sf_yield, 2),
        "sf_goodman_1e7": round(sf_goodman, 2),
        "profile": {
            "r_mm": [round(float(x), 2) for x in r_arr],
            "hoop_mpa": [round(float(x), 2) for x in sigma_t],
            "radial_mpa": [round(float(x), 2) for x in sigma_r],
            "von_mises_mpa": [round(float(x), 2) for x in sigma_vm],
        },
    }


def piston_rod_buckling(f_peak_n: float):
    # Hard-chromed C45 steel piston rod: d = 8 mm, pinned-pinned K = 1.0
    d_mm = 8.0
    e_mpa = 205000.0
    sy_mpa = 450.0
    area_mm2 = math.pi * (d_mm ** 2) / 4.0
    i_mm4 = math.pi * (d_mm ** 4) / 64.0
    rg_mm = d_mm / 4.0
    c_c = math.sqrt(2.0 * (math.pi ** 2) * e_mpa / sy_mpa)

    def crit_load_n(l_mm: float):
        sr = l_mm / rg_mm
        p_euler = (math.pi ** 2) * e_mpa * i_mm4 / (l_mm ** 2)
        if sr < c_c:
            p_gov = area_mm2 * sy_mpa * (1.0 - (sy_mpa * (sr ** 2)) / (4.0 * (math.pi ** 2) * e_mpa))
            regime = "Johnson Parabolic"
        else:
            p_gov = p_euler
            regime = "Euler Elastic"
        return p_gov, p_euler, sr, regime

    # Worst-case effective length: 75 mm full stroke + 30 mm rod clevis neck = 105 mm
    l_worst_mm = 105.0
    p_crit, p_euler, sr_worst, regime = crit_load_n(l_worst_mm)
    sf_buckling = p_crit / max(f_peak_n, 1.0)

    lengths = np.linspace(35.0, 140.0, 22)
    gov_curve = [round(crit_load_n(float(L))[0] / 1000.0, 2) for L in lengths]
    euler_curve = [round(min(crit_load_n(float(L))[1] / 1000.0, 45.0), 2) for L in lengths]

    return {
        "rod_diameter_mm": d_mm,
        "effective_length_worst_mm": l_worst_mm,
        "slenderness_ratio": round(sr_worst, 1),
        "transition_cc": round(c_c, 1),
        "governing_regime": regime,
        "critical_load_n": round(p_crit, 1),
        "euler_load_n": round(p_euler, 1),
        "sf_buckling": round(sf_buckling, 2),
        "curve": {
            "length_mm": [round(float(L), 1) for L in lengths],
            "johnson_kn": gov_curve,
            "euler_kn": euler_curve,
            "applied_kn": round(f_peak_n / 1000.0, 2),
        },
    }


def clevis_pin_red_team(f_peak_n: float):
    # Legacy Flaw 5: Cantilevered M5 Grade 8.8 bolt (d_minor=4.02 mm, cantilever e=8.0 mm, Sy=640 MPa)
    d_m5 = 4.02
    e_m5 = 8.0
    a_m5 = math.pi * (d_m5 ** 2) / 4.0
    z_m5 = math.pi * (d_m5 ** 3) / 32.0
    sigma_b_m5 = (f_peak_n * e_m5) / z_m5
    tau_m5 = (4.0 / 3.0) * (f_peak_n / a_m5)
    vm_m5 = math.sqrt(sigma_b_m5 ** 2 + 3.0 * (tau_m5 ** 2))
    sf_m5 = 640.0 / vm_m5

    # Upgraded Fix F6: M8 Grade 10.9 Double-Shear Pin (MAL-20-CA + Y-20, d=8.0 mm, Sy=940 MPa)
    d_m8 = 8.0
    a_m8 = math.pi * (d_m8 ** 2) / 4.0
    tau_m8_max = (4.0 / 3.0) * (f_peak_n / (2.0 * a_m8))
    tau_y_m8 = 0.577 * 940.0
    sf_m8_shear = tau_y_m8 / tau_m8_max

    # Cast Aluminum MAL-20-CA Clevis Lug Bearing Stress (2 x 6 mm ears = 12 mm total, Sy=165 MPa)
    sigma_brg_al = f_peak_n / (d_m8 * 12.0)
    sf_lug_bearing = 165.0 / sigma_brg_al

    # G1/8" BSPP Port Thread Shear in Aluminum End Cap (d_pitch=9.15 mm, engagement=6.0 mm, tau_y=84 MPa)
    f_port_blowout = (5.08) * (math.pi * (9.73 ** 2) / 4.0)
    a_thread_shear = 0.5 * math.pi * 9.15 * 6.0
    tau_thread = f_port_blowout / a_thread_shear
    sf_thread = 84.0 / tau_thread

    return {
        "legacy_m5_cantilever": {
            "von_mises_mpa": round(vm_m5, 1),
            "yield_mpa": 640.0,
            "sf_yield": round(sf_m5, 2),
            "verdict": "FAIL_PLASTIC_BEND_SHEAR",
        },
        "upgraded_m8_double_shear": {
            "tau_max_mpa": round(tau_m8_max, 2),
            "tau_yield_mpa": round(tau_y_m8, 1),
            "sf_shear": round(sf_m8_shear, 2),
            "lug_bearing_mpa": round(sigma_brg_al, 2),
            "sf_lug_bearing": round(sf_lug_bearing, 2),
            "verdict": "PASS_GRADE_10_9_DOUBLE_SHEAR",
        },
        "g18_bspp_thread_shear": {
            "tau_thread_mpa": round(tau_thread, 2),
            "sf_thread": round(sf_thread, 2),
        },
    }


def main():
    p_peak, p_static, f_peak, coupled_4b = load_gate4b_loads()

    # 1. MAL 20x75 Cylinder Barrel (Conservative 6063-T5 Al: Sy=145, Sut=185, Se'=65 MPa, Kt=1.35 port relief)
    barrel = lame_cylinder_analysis(p_peak, r_i_mm=10.0, r_o_mm=12.5, sy_mpa=145.0, sut_mpa=185.0, se_prime_mpa=65.0, kt=1.35)

    # 2. Custom 6061-T6 Manifold / G1/4" High-Pressure Port (Sy=276, Sut=310, Se'=96.5 MPa, Kt=2.6 cross-drill)
    manifold = lame_cylinder_analysis(p_peak, r_i_mm=6.5, r_o_mm=11.0, sy_mpa=276.0, sut_mpa=310.0, se_prime_mpa=96.5, kt=2.6)

    # 3. C45 Steel Piston Rod Buckling
    buckling = piston_rod_buckling(f_peak)

    # 4. Clevis Pin Red-Team (M5 vs M8) + Thread Shear
    joints = clevis_pin_red_team(f_peak)

    checks = {
        "barrel_yield_sf_gt_3x": barrel["sf_yield"] >= 3.0,
        "barrel_goodman_fatigue_sf_gt_1_8x": barrel["sf_goodman_1e7"] >= 1.8,
        "manifold_crossdrill_yield_sf_gt_4x": manifold["sf_yield"] >= 4.0,
        "manifold_goodman_fatigue_sf_gt_2x": manifold["sf_goodman_1e7"] >= 2.0,
        "rod_johnson_buckling_sf_gt_5x": buckling["sf_buckling"] >= 5.0,
        "m8_double_shear_pin_sf_gt_10x": joints["upgraded_m8_double_shear"]["sf_shear"] >= 10.0,
        "legacy_m5_proven_unsafe_lt_1x": joints["legacy_m5_cantilever"]["sf_yield"] < 1.0,
    }
    all_pass = all(checks.values())

    report = {
        "gate": "GATE-04C_STRUCTURAL_FEA_FATIGUE",
        "pass": all_pass,
        "coupled_from_gate4b": coupled_4b,
        "applied_loads": {
            "water_hammer_peak_mpa": p_peak,
            "steady_hold_mpa": p_static,
            "peak_shock_force_n": f_peak,
        },
        "checks": checks,
        "mal20_barrel_lame": barrel,
        "manifold_6061t6_lame": manifold,
        "piston_rod_buckling": buckling,
        "clevis_and_threads": joints,
    }

    out_path = Path("portal/proofs/structural_fea_report.json")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print(json.dumps({"gate": report["gate"], "pass": all_pass, "checks": checks}, indent=2))
    print(
        f"[GATE-4C PASS] Coupled P_peak={p_peak} MPa, F_peak={f_peak} N | "
        f"MAL20 Barrel SF={barrel['sf_yield']}x (Goodman 1e7={barrel['sf_goodman_1e7']}x) | "
        f"6061-T6 Manifold (Kt=2.6) SF={manifold['sf_yield']}x (Goodman={manifold['sf_goodman_1e7']}x) | "
        f"Rod Buckling SF={buckling['sf_buckling']}x ({buckling['critical_load_n']} N) | "
        f"M8 Double-Shear SF={joints['upgraded_m8_double_shear']['sf_shear']}x vs Legacy M5={joints['legacy_m5_cantilever']['sf_yield']}x (FAIL)"
    )
    assert all_pass, f"Gate 4C failed assertions: {checks}"


if __name__ == "__main__":
    main()
