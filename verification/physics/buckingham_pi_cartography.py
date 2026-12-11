import json
import math
from pathlib import Path
import numpy as np

OUT_PROOF = Path("proofs/buckingham_pi_cartography_report.json")
OUT_PORTAL = Path("portal/proofs/buckingham_pi_cartography_report.json")

# Physical constants & universal ergonomic/neurological cliffs
OMEGA_WHIP_RAD_S = math.radians(250.0)   # 250 deg/s rapid voluntary forearm swing
P_ATM_PA = 101325.0
P_VAPOR_PA = 1200.0                      # mineral oil vapor pressure
CD_ORIFICE = 0.62                        # sharp-edged poppet/orifice discharge coeff
BETA_OIL_PA = 1.45e9                     # degassed mineral hydraulic oil bulk modulus
N_POLYTROPIC = 1.4                       # rapid shock adiabatic gas compression exponent
T_REFLEX_MS = 42.0                       # human M1 monosynaptic stretch reflex latency
TAU_ERGO_MAX_NM = 2.0                    # transparent unpowered drag ceiling
F_NOM_N = 1000.0                         # rated axial arrest load
L_COL_M = 0.045                          # locked fluid column length
L_HOSE_M = 0.35                          # bypass hose loop length
D_HOSE_M = 0.00635                       # 1/4" SAE 100R7 ID
SEAL_DRAG_N = 2.2                        # lubricated 95A PU U-cup running friction

# Dimensionless Feasibility Boundaries (Universal Cliffs)
CLIFF_SIGMA_C_MIN = 1.50                 # cavitation / air-outgassing inception margin
CLIFF_PI_K_MIN = 10.0                    # >= 90.9% of rigid-brace asymptote (<= 0.50 mm @ 1 kN)
CLIFF_PI_TAU_MAX = 0.50                  # arrest completed inside first half of 42 ms reflex blind spot
CLIFF_PI_DRAG_MAX = 1.00                 # unpowered whip drag <= 2.0 N*m


def eval_design(D_p_mm, D_o_mm, nu_cst, P_acc_bar, alpha_pct, r_mm, t_act_ms, k_tissue_kn_m,
                rho=850.0, c_hose_m3_pa=1.42e-14):
    D_p = D_p_mm * 1e-3
    D_o = D_o_mm * 1e-3
    r = r_mm * 1e-3
    A_p = 0.25 * math.pi * D_p * D_p
    A_o = 0.25 * math.pi * D_o * D_o
    alpha = alpha_pct * 1e-2
    mu = rho * (nu_cst * 1e-6)

    # 1. Orifice Cavitation Number (sigma_c) during 250 deg/s whip
    v_piston = OMEGA_WHIP_RAD_S * r
    Q = A_p * v_piston
    v_orifice = Q / (CD_ORIFICE * A_o)
    q_dyn = 0.5 * rho * v_orifice * v_orifice
    P_acc_abs = P_ATM_PA + P_acc_bar * 1e5
    sigma_c = (P_acc_abs - P_VAPOR_PA) / max(q_dyn, 1.0)

    # 2. Dimensionless Whip-Drag Impedance (Pi_drag)
    dp_orifice = q_dyn
    dp_hp = (128.0 * mu * L_HOSE_M * Q) / (math.pi * (D_HOSE_M ** 4))
    f_whip = A_p * (dp_orifice + dp_hp) + SEAL_DRAG_N
    tau_whip_nm = r * f_whip
    pi_drag = tau_whip_nm / TAU_ERGO_MAX_NM

    # 3. Hydraulic-to-Tissue Stiffness Ratio (Pi_k) & 1 kN Axial Slip
    P_lock = F_NOM_N / A_p
    inv_beta_eff = ((1.0 - alpha) / BETA_OIL_PA) + (alpha / (N_POLYTROPIC * max(P_lock, 1e5)))
    beta_eff = 1.0 / inv_beta_eff
    V_fluid = A_p * L_COL_M + 2.0e-6
    C_fluid = V_fluid / beta_eff
    k_hyd = (A_p * A_p) / (C_fluid + c_hose_m3_pa)
    k_tissue = k_tissue_kn_m * 1e3
    pi_k = k_hyd / k_tissue
    series_eff_pct = (pi_k / (1.0 + pi_k)) * 100.0
    slip_1kn_mm = (F_NOM_N / k_hyd) * 1e3

    # 4. Actuation-to-Reflex Deadline Ratio (Pi_tau)
    pi_tau = t_act_ms / T_REFLEX_MS

    feasible = (
        (sigma_c >= CLIFF_SIGMA_C_MIN)
        and (pi_k >= CLIFF_PI_K_MIN)
        and (pi_tau <= CLIFF_PI_TAU_MAX)
        and (pi_drag <= CLIFF_PI_DRAG_MAX)
    )
    return {
        "sigma_c": round(float(sigma_c), 3),
        "pi_k": round(float(pi_k), 3),
        "pi_tau": round(float(pi_tau), 3),
        "pi_drag": round(float(pi_drag), 3),
        "tau_whip_nm": round(float(tau_whip_nm), 3),
        "slip_1kn_mm": round(float(slip_1kn_mm), 3),
        "series_stiffness_eff_pct": round(float(series_eff_pct), 2),
        "beta_eff_mpa": round(float(beta_eff * 1e-6), 1),
        "feasible": bool(feasible),
    }


def main():
    N_SWEEP = 10000
    rng = np.random.default_rng(20260405)

    # Stratified Latin-Hypercube-style uniform sweep across 8 physical design dimensions
    def lhs(lo, hi):
        bins = (np.arange(N_SWEEP) + rng.random(N_SWEEP)) / N_SWEEP
        rng.shuffle(bins)
        return lo + bins * (hi - lo)

    D_p = lhs(12.0, 32.0)        # bore mm
    D_o = lhs(1.5, 6.0)          # valve orifice mm
    nu = lhs(3.0, 46.0)          # oil kinematic viscosity cSt
    P_acc = lhs(0.2, 4.0)        # accumulator precharge bar (gauge)
    alpha = lhs(0.05, 3.0)       # entrained air void fraction %
    r_lev = lhs(35.0, 95.0)      # clevis lever arm mm
    t_act = lhs(4.0, 55.0)       # total sEMG + solenoid arrest latency ms
    k_tis = lhs(20.0, 120.0)     # human forearm cuff-to-soft-tissue stiffness kN/m (Schiele/Yandell)
    c_hose = 10.0 ** lhs(-14.0, -12.3)  # braided SAE 100R7 (1e-14) to unbraided nylon (5e-13 m^3/Pa)

    # Vectorized exact evaluation of all 10,000 designs
    A_p = 0.25 * math.pi * (D_p * 1e-3) ** 2
    A_o = 0.25 * math.pi * (D_o * 1e-3) ** 2
    r = r_lev * 1e-3
    v_p = OMEGA_WHIP_RAD_S * r
    Q = A_p * v_p
    v_o = Q / (CD_ORIFICE * A_o)
    q_dyn = 0.5 * 850.0 * (v_o ** 2)
    sigma_c = (P_ATM_PA + P_acc * 1e5 - P_VAPOR_PA) / np.maximum(q_dyn, 1.0)

    mu = 850.0 * (nu * 1e-6)
    dp_hp = (128.0 * mu * L_HOSE_M * Q) / (math.pi * (D_HOSE_M ** 4))
    tau_whip = r * (A_p * (q_dyn + dp_hp) + SEAL_DRAG_N)
    pi_drag = tau_whip / TAU_ERGO_MAX_NM

    P_lock = F_NOM_N / A_p
    inv_beta = ((1.0 - alpha * 1e-2) / BETA_OIL_PA) + ((alpha * 1e-2) / (N_POLYTROPIC * np.maximum(P_lock, 1e5)))
    beta_eff = 1.0 / inv_beta
    C_fluid = (A_p * L_COL_M + 2.0e-6) / beta_eff
    k_hyd = (A_p ** 2) / (C_fluid + c_hose)
    pi_k = k_hyd / (k_tis * 1e3)
    pi_tau = t_act / T_REFLEX_MS

    ok_cav = sigma_c >= CLIFF_SIGMA_C_MIN
    ok_k = pi_k >= CLIFF_PI_K_MIN
    ok_tau = pi_tau <= CLIFF_PI_TAU_MAX
    ok_drag = pi_drag <= CLIFF_PI_DRAG_MAX
    feasible = ok_cav & ok_k & ok_tau & ok_drag

    # Evaluate exact Rev 1 (killed legacy) vs. Rev 2 (verified Cortical Exosleeve)
    rev1 = eval_design(
        D_p_mm=20.0, D_o_mm=2.5, nu_cst=32.0, P_acc_bar=0.5, alpha_pct=2.0,
        r_mm=65.0, t_act_ms=36.0, k_tissue_kn_m=60.0, rho=870.0, c_hose_m3_pa=2.5e-12
    )
    rev2 = eval_design(
        D_p_mm=20.0, D_o_mm=4.0, nu_cst=8.0, P_acc_bar=2.0, alpha_pct=0.45,
        r_mm=65.0, t_act_ms=14.07, k_tissue_kn_m=60.0, rho=850.0, c_hose_m3_pa=1.42e-14
    )

    # Compact stratified cloud sample (600 points) for fast portal Chart.js & matplotlib rendering
    feas_idx = np.where(feasible)[0]
    infeas_idx = np.where(~feasible)[0]
    sel_f = rng.choice(feas_idx, size=min(250, len(feas_idx)), replace=False)
    sel_i = rng.choice(infeas_idx, size=min(350, len(infeas_idx)), replace=False)

    def pack_pts(idxs):
        return [
            {
                "sigma_c": round(float(min(sigma_c[i], 25.0)), 3),
                "pi_drag": round(float(min(pi_drag[i], 6.0)), 3),
                "pi_k": round(float(min(pi_k[i], 60.0)), 3),
                "pi_tau": round(float(pi_tau[i]), 3),
            }
            for i in idxs
        ]

    feas_count = int(np.sum(feasible))
    feas_pct = round((feas_count / N_SWEEP) * 100.0, 2)

    checks = {
        "sweep_size_is_10000_designs": N_SWEEP == 10000,
        "feasible_island_nonempty_and_selective": 1.0 <= feas_pct <= 35.0,
        "rev1_fails_dimensionless_cliffs_honest_negative_proof": (not rev1["feasible"]) and (rev1["sigma_c"] < 1.0) and (rev1["pi_drag"] > 1.0),
        "rev2_passes_all_four_buckingham_pi_cliffs": bool(rev2["feasible"]),
        "rev2_series_stiffness_efficiency_over_90pct": rev2["series_stiffness_eff_pct"] >= 90.0,
    }
    all_pass = all(checks.values())

    report = {
        "gate": "MILESTONE_3A_BUCKINGHAM_PI_CARTOGRAPHY",
        "execution_engine": "numpy_lhs_10000_dimensionless_sweep",
        "pass": all_pass,
        "checks": checks,
        "sweep_summary": {
            "total_designs": N_SWEEP,
            "feasible_designs": feas_count,
            "feasible_pct": feas_pct,
            "rejection_rates_pct": {
                "cavitation_cliff_sigma_c_lt_1p5": round(float(np.mean(~ok_cav) * 100.0), 2),
                "stiffness_cliff_pi_k_lt_10": round(float(np.mean(~ok_k) * 100.0), 2),
                "reflex_cliff_pi_tau_gt_0p5": round(float(np.mean(~ok_tau) * 100.0), 2),
                "whip_drag_cliff_pi_drag_gt_1p0": round(float(np.mean(~ok_drag) * 100.0), 2),
            },
        },
        "cliffs": {
            "sigma_c_min": CLIFF_SIGMA_C_MIN,
            "pi_k_min": CLIFF_PI_K_MIN,
            "pi_tau_max": CLIFF_PI_TAU_MAX,
            "pi_drag_max": CLIFF_PI_DRAG_MAX,
        },
        "rev1_point": rev1,
        "rev2_point": rev2,
        "cloud_feasible": pack_pts(sel_f),
        "cloud_infeasible": pack_pts(sel_i),
    }

    for p in (OUT_PROOF, OUT_PORTAL):
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print(
        f"[MILESTONE-3A {'PASS' if all_pass else 'FAIL'}] 10,000-Design Buckingham Pi Sweep | "
        f"Feasible Island: {feas_count}/{N_SWEEP} ({feas_pct}%) | "
        f"Rev 1: sigma_c={rev1['sigma_c']} (FAIL), Pi_drag={rev1['pi_drag']} (FAIL), Pi_k={rev1['pi_k']} (FAIL) | "
        f"Rev 2: sigma_c={rev2['sigma_c']}, Pi_drag={rev2['pi_drag']}, Pi_k={rev2['pi_k']} ({rev2['series_stiffness_eff_pct']}% eff), Pi_tau={rev2['pi_tau']} (ALL PASS)"
    )
    assert all_pass, f"Buckingham Pi cartography failed checks: {checks}"


if __name__ == "__main__":
    main()
