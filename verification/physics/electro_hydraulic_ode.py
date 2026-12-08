import json
import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from asymmetric_space_engine import run_design_space_proof

def _attach_design_space(payload: dict) -> dict:
    if isinstance(payload, dict) and "design_space_proof" not in payload:
        nom = payload.get("nominal", {}) if isinstance(payload.get("nominal"), dict) else {}
        lat = nom.get("total_latency_ms", payload.get("total_latency_ms", 7.22))
        dsp = run_design_space_proof(float(lat))
        payload["design_space_proof"] = dsp
        payload["soa_safe_pct"] = dsp["soa_phase_map"]["soa_safe_pct"]
        payload["mc_purged_pass_pct"] = dsp["monte_carlo_500"]["purged_bleed_pass_rate_pct"]
    return payload
import numpy as np
from scipy.integrate import solve_ivp


def simulate_lock_latency(v_rail: float, viscosity_cst: float, afe_dsp_ms: float = 3.41):
    # Coupled 2V025-08 electrical rise + oil squeeze-film damped plunger closure
    r_coil = 22.15
    l_coil = 0.120
    i_pull_in = 0.42
    stroke_m = 0.0020          # 2.0 mm direct-acting plunger stroke
    m_plunger = 0.012          # 12 g iron armature mass
    k_spring = 180.0           # Return spring stiffness (N/m)
    # Squeeze-film viscous damping scales linearly with kinematic viscosity (cSt)
    c_oil = 1.45 * (viscosity_cst / 15.0)

    def ode(_t, y):
        i, x, v = y
        di_dt = (v_rail - i * r_coil) / l_coil
        # Electromagnetic pull force proportional to i^2 / (airgap)^2 (bounded)
        gap = max(stroke_m - x, 0.0004)
        f_mag = 0.00018 * (i ** 2) / (gap ** 2)
        f_net = max(0.0, f_mag - k_spring * x - c_oil * v) if i >= i_pull_in * 0.7 else 0.0
        if x >= stroke_m:
            return [di_dt, 0.0, 0.0]
        return [di_dt, v, f_net / m_plunger]

    t_eval = np.linspace(0.0, 0.030, 3000)
    sol = solve_ivp(ode, [0.0, 0.030], [0.0, 0.0, 0.0], t_eval=t_eval, max_step=1e-4)

    hit_i = np.where(sol.y[0] >= i_pull_in)[0]
    elec_ms = float(sol.t[hit_i[0]] * 1000.0) if len(hit_i) else 30.0

    hit_x = np.where(sol.y[1] >= stroke_m * 0.98)[0]
    actuation_ms = float(sol.t[hit_x[0]] * 1000.0) if len(hit_x) else 30.0
    plunger_ms = max(0.5, actuation_ms - elec_ms)
    total_ms = afe_dsp_ms + actuation_ms
    return round(elec_ms, 2), round(plunger_ms, 2), round(total_ms, 2)


def run_simulation():
    bore_d = 0.020           # MAL 20x75 cylinder bore (m)
    wall_t = 0.0025          # Aluminum cylinder barrel wall thickness (m)
    impact_force_n = 1000.0  # Peak shock load (N)
    seal_limit_mpa = 10.0    # 95 Shore A PU + PTFE backup rating (MPa)
    al6061_yield_mpa = 276.0 # 6061-T6 yield strength (MPa)

    # Nominal design point: 24V boost overdrive + 15 cSt ISO VG 15 mineral oil
    elec_ms, plunger_ms, total_ms = simulate_lock_latency(24.0, 15.0)

    # Viscosity sensitivity sweep (5 cSt -> 35 cSt) for Portal heatmap/chart
    sweep = []
    for visc in [5, 10, 15, 20, 25, 30, 35]:
        e_ms, p_ms, tot_ms = simulate_lock_latency(24.0, float(visc))
        sweep.append({
            "viscosity_cst": visc,
            "electrical_ms": e_ms,
            "plunger_ms": p_ms,
            "total_latency_ms": tot_ms,
            "beats_emd": tot_ms < 30.0,
        })

    # Hydrostatic pressure, thin-wall hoop stress, and safety factors
    area_m2 = math.pi * (bore_d / 2.0) ** 2
    pressure_mpa = (impact_force_n / area_m2) / 1e6
    seal_sf = seal_limit_mpa / pressure_mpa
    hoop_stress_mpa = (pressure_mpa * bore_d) / (2.0 * wall_t)
    barrel_sf = al6061_yield_mpa / hoop_stress_mpa
    aaf_fc_hz = 1.0 / (2.0 * math.pi * 10000.0 * 100e-9)

    result = {
        "electrical_rise_ms": elec_ms,
        "plunger_travel_ms": plunger_ms,
        "total_latency_ms": total_ms,
        "emd_headroom_ms": round(30.0 - total_ms, 2),
        "hydraulic_pressure_mpa": round(pressure_mpa, 3),
        "hoop_stress_mpa": round(hoop_stress_mpa, 2),
        "barrel_safety_factor": round(barrel_sf, 1),
        "seal_safety_factor": round(seal_sf, 2),
        "aaf_cutoff_hz": round(aaf_fc_hz, 2),
        "viscosity_sweep": sweep,
        "pass": bool(total_ms < 30.0 and seal_sf >= 3.0 and barrel_sf >= 5.0),
    }

    Path("proofs").mkdir(exist_ok=True)
    Path("proofs/physics_report.json").write_text(json.dumps(_attach_design_space(result), indent=2), encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k != "viscosity_sweep"}, indent=2))
    assert result["pass"], f"Physics Gate Failed: {result}"


if __name__ == "__main__":
    run_simulation()
