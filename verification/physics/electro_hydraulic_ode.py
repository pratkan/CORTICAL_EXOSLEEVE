import json
import math
from pathlib import Path
import numpy as np
from scipy.integrate import solve_ivp


def run_simulation():
    # Cortical Exosleeve V34001.0 Electro-Hydraulic Parameters
    v_overdrive = 24.0       # MT3608 overdrive rail (V)
    r_coil = 22.15           # 2V025-08 coil resistance (Ohm)
    l_coil = 0.045           # Coil inductance (H)
    i_pull_in = 0.45         # Solenoid pull-in current threshold (A)
    bore_d = 0.020           # MAL 20x75 cylinder bore diameter (m)
    impact_force_n = 1000.0  # Peak axial shock load (N)
    seal_limit_mpa = 10.0    # 95 Shore A PU + PTFE backup seal rating (MPa)
    afe_dsp_ms = 3.41        # AFE + Core 0 TKEO + Core 1 atomic trigger (ms)

    # 1. RL Overdrive Current ODE: di/dt = (V - i*R) / L
    def coil_ode(_t, y):
        return [(v_overdrive - y[0] * r_coil) / l_coil]

    sol = solve_ivp(coil_ode, [0.0, 0.015], [0.0], t_eval=np.linspace(0.0, 0.015, 1500))
    idx = int(np.argmax(sol.y[0] >= i_pull_in))
    electrical_rise_ms = float(sol.t[idx] * 1000.0)
    plunger_travel_ms = 1.50
    total_latency_ms = round(afe_dsp_ms + electrical_rise_ms + plunger_travel_ms, 2)

    # 2. Hydrostatic Pressure & Seal Safety Factor
    area_m2 = math.pi * (bore_d / 2.0) ** 2
    pressure_mpa = (impact_force_n / area_m2) / 1e6
    seal_sf = seal_limit_mpa / pressure_mpa

    # 3. Passive RC Anti-Aliasing Filter Cutoff Check (R=1k, C=1uF)
    r_aaf = 1000.0
    c_aaf = 1.0e-6
    fc_aaf_hz = 1.0 / (2.0 * math.pi * r_aaf * c_aaf)

    result = {
        "electrical_rise_ms": round(electrical_rise_ms, 2),
        "plunger_travel_ms": plunger_travel_ms,
        "total_latency_ms": total_latency_ms,
        "emd_headroom_ms": round(30.0 - total_latency_ms, 2),
        "hydraulic_pressure_mpa": round(pressure_mpa, 3),
        "seal_safety_factor": round(seal_sf, 2),
        "aaf_cutoff_hz": round(fc_aaf_hz, 2),
        "pass": bool(total_latency_ms < 30.0 and seal_sf >= 3.0),
    }

    Path("proofs").mkdir(exist_ok=True)
    Path("proofs/physics_report.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    assert result["pass"], f"Physics Gate Failed: {result}"


if __name__ == "__main__":
    run_simulation()
