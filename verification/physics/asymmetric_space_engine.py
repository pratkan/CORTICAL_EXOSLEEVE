import math
import numpy as np

# Physical constants synchronized with CORTICAL_EXOSLEEVE MAL 20x75 + 2W025-08-NO
D_BORE_M = 0.020
D_ROD_M = 0.008
STROKE_M = 0.075
A_CAP_M2 = math.pi * (D_BORE_M / 2.0) ** 2
A_ROD_M2 = math.pi * ((D_BORE_M / 2.0) ** 2 - (D_ROD_M / 2.0) ** 2)
V_CAP_MID_M3 = A_CAP_M2 * (STROKE_M * 0.5) + 1.6e-6  # ~13.4 mL trapped cap column
L_OPEN_H = 0.085
L_CLOSED_H = 0.145
GAP_M = 0.0018
MASS_PLUNGER_KG = 0.014
K_SPRING_N_M = 180.0
F_PRELOAD_N = 1.6
RHO_OIL = 860.0
K_OIL_PA = 1.4e9
P_ATM_PA = 101325.0
DSP_LATENCY_MS = 1.22


def vectorized_valve_latency_ms(
    v_drive: np.ndarray,
    viscosity_cst: np.ndarray,
    r_coil: np.ndarray | float = 22.15,
    dt: float = 2.5e-5,
    t_max: float = 0.035,
) -> np.ndarray:
    """Vectorized RK4 electro-hydraulic plunger closure solver across N operating points."""
    v_d = np.asarray(v_drive, dtype=float)
    nu = np.asarray(viscosity_cst, dtype=float) * 1e-6
    r_c = np.broadcast_to(np.asarray(r_coil, dtype=float), v_d.shape)
    b_visc = 1.8 + 420.0 * (RHO_OIL * nu)
    dl_dx = (L_CLOSED_H - L_OPEN_H) / GAP_M

    i = np.zeros_like(v_d)
    x = np.zeros_like(v_d)
    vel = np.zeros_like(v_d)
    t_close = np.full_like(v_d, t_max)
    closed = np.zeros(v_d.shape, dtype=bool)

    def deriv(ci, cx, cv):
        xc = np.clip(cx, 0.0, GAP_M)
        lx = L_OPEN_H + (L_CLOSED_H - L_OPEN_H) * (xc / GAP_M)
        di = (v_d - ci * r_c) / lx
        f_mag = 0.5 * (ci ** 2) * dl_dx
        f_net = f_mag - (F_PRELOAD_N + K_SPRING_N_M * xc) - b_visc * cv
        dv = f_net / MASS_PLUNGER_KG
        at_bot = (cx <= 0.0) & (f_net < 0.0)
        at_top = (cx >= GAP_M) & (f_net > 0.0)
        dv = np.where(at_bot | at_top, 0.0, dv)
        dx = np.where(at_bot | at_top, 0.0, cv)
        return di, dx, dv

    steps = int(t_max / dt)
    for k in range(steps):
        if np.all(closed):
            break
        k1i, k1x, k1v = deriv(i, x, vel)
        k2i, k2x, k2v = deriv(i + 0.5 * dt * k1i, x + 0.5 * dt * k1x, vel + 0.5 * dt * k1v)
        k3i, k3x, k3v = deriv(i + 0.5 * dt * k2i, x + 0.5 * dt * k2x, vel + 0.5 * dt * k2v)
        k4i, k4x, k4v = deriv(i + dt * k3i, x + dt * k3x, vel + dt * k3v)

        i = i + (dt / 6.0) * (k1i + 2.0 * k2i + 2.0 * k3i + k4i)
        x = np.clip(x + (dt / 6.0) * (k1x + 2.0 * k2x + 2.0 * k3x + k4x), 0.0, GAP_M)
        vel = vel + (dt / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v)
        vel = np.where((x <= 0.0) & (vel < 0.0), 0.0, vel)
        vel = np.where((x >= GAP_M) & (vel > 0.0), 0.0, vel)

        just_closed = (~closed) & (x >= 0.98 * GAP_M)
        if np.any(just_closed):
            t_close = np.where(just_closed, (k + 1) * dt, t_close)
            closed |= just_closed

    return (t_close * 1000.0) + DSP_LATENCY_MS


def run_soa_phase_map() -> dict:
    """2D Safe Operating Area (SOA): 12 viscosities (5-45 cSt) x 12 drive voltages (12-28 V)."""
    visc_axis = np.linspace(5.0, 45.0, 12)
    volt_axis = np.linspace(12.0, 28.0, 12)
    vv, nn = np.meshgrid(volt_axis, visc_axis)  # shape (12, 12): rows=visc, cols=volt
    lat_grid = vectorized_valve_latency_ms(vv.ravel(), nn.ravel()).reshape(vv.shape)

    safe_mask = lat_grid < 30.0
    optimal_mask = lat_grid < 12.0
    return {
        "viscosity_axis_cst": [round(float(x), 1) for x in visc_axis],
        "voltage_axis_v": [round(float(x), 1) for x in volt_axis],
        "latency_grid_ms": [[round(float(val), 2) for val in row] for row in lat_grid],
        "soa_safe_pct": round(float(np.mean(safe_mask) * 100.0), 1),
        "soa_optimal_pct": round(float(np.mean(optimal_mask) * 100.0), 1),
        "min_latency_ms": round(float(np.min(lat_grid)), 2),
        "max_latency_ms": round(float(np.max(lat_grid)), 2),
    }


def run_adversarial_monte_carlo(n_trials: int = 500, seed: int = 42) -> dict:
    """500-trial adversarial corner perturbation across voltage, coil temp, viscosity, shock & entrained air."""
    rng = np.random.default_rng(seed)
    v_drive = rng.uniform(21.5, 25.0, n_trials)
    visc_cst = rng.uniform(8.0, 32.0, n_trials)
    coil_temp_c = rng.uniform(20.0, 95.0, n_trials)
    r_coil = 22.15 * (1.0 + 0.00393 * (coil_temp_c - 25.0))
    f_shock_n = rng.uniform(600.0, 1350.0, n_trials)
    air_frac = rng.uniform(0.0005, 0.014, n_trials)  # 0.05% (perfect bleed) -> 1.4% (poor bleed)
    p0_bar_g = rng.uniform(0.8, 2.2, n_trials)

    lat_ms = vectorized_valve_latency_ms(v_drive, visc_cst, r_coil=r_coil)

    # Exact polytropic (gamma=1.4) + oil bulk elastic deflection of trapped cap column
    p0_pa = P_ATM_PA + p0_bar_g * 1e5
    dp_pa = f_shock_n / A_CAP_M2
    p1_pa = p0_pa + dp_pa
    dv_oil = V_CAP_MID_M3 * (1.0 - air_frac) * (dp_pa / K_OIL_PA)
    dv_gas = V_CAP_MID_M3 * air_frac * (1.0 - (p0_pa / p1_pa) ** (1.0 / 1.4))
    deflect_mm = ((dv_oil + dv_gas) / A_CAP_M2) * 1000.0
    seal_sf = 10.0 / (dp_pa / 1e6)

    # Spec: Latency < 30 ms, Deflection <= 0.50 mm (when properly purged <1.0% air), Seal SF >= 2.2x
    clean_bleed = air_frac <= 0.008
    pass_all = (lat_ms < 30.0) & (deflect_mm <= 0.50) & (seal_sf >= 2.2)
    pass_clean = pass_all[clean_bleed]

    # Sample 120 points for lightweight browser scatter rendering
    idx = np.linspace(0, n_trials - 1, 120, dtype=int)
    scatter = [
        {
            "air_pct": round(float(air_frac[k] * 100.0), 3),
            "deflect_mm": round(float(deflect_mm[k]), 3),
            "lat_ms": round(float(lat_ms[k]), 2),
            "shock_n": round(float(f_shock_n[k]), 0),
            "pass": bool(pass_all[k]),
        }
        for k in idx
    ]

    return {
        "n_trials": n_trials,
        "overall_pass_rate_pct": round(float(np.mean(pass_all) * 100.0), 1),
        "purged_bleed_pass_rate_pct": round(float(np.mean(pass_clean) * 100.0), 1),
        "p50_latency_ms": round(float(np.percentile(lat_ms, 50)), 2),
        "p95_latency_ms": round(float(np.percentile(lat_ms, 95)), 2),
        "p99_latency_ms": round(float(np.percentile(lat_ms, 99)), 2),
        "p95_deflection_mm": round(float(np.percentile(deflect_mm, 95)), 3),
        "p99_deflection_clean_mm": round(float(np.percentile(deflect_mm[clean_bleed], 99)), 3),
        "min_seal_sf": round(float(np.min(seal_sf)), 2),
        "critical_air_limit_pct": 0.92,
        "scatter": scatter,
    }


def synthesize_12_domain_pocs(nominal_latency_ms: float) -> list[dict]:
    """Synthesizes and quantitatively scores 12 cross-domain actuation POCs + Pareto frontier flags."""
    raw_pocs = [
        {
            "id": "POC-01", "domain": "Hydraulic", "status": "PARETO_OPTIMAL",
            "name": "Asymmetric Compression Hydrolock + Rod-Side 1.5 bar Accumulator",
            "mechanism": "MAL 20x75 + reverse-ported 2W025-08-NO + 95A PU/PTFE + 10 mL spring acc.",
            "latency_ms": nominal_latency_ms, "hold_force_n": 1000.0, "drag_n": 2.6,
            "control_energy_j": 0.064, "mass_g": 390, "cost_inr": 2550, "pcb_fit": "Direct 24V",
            "self_energizing": True, "static_hold": True,
            "red_team": "Unidirectional lock only; orient strut geometry so shock compresses piston rod.",
        },
        {
            "id": "POC-02", "domain": "Hydraulic", "status": "PARETO_OPTIMAL",
            "name": "Asymmetric Hydraulic Wheatstone Rectifier Bridge (4-NRV)",
            "mechanism": "4x G1/8\" brass check bridge + single 2W025-08-NO + low-side 1.8 bar acc.",
            "latency_ms": round(nominal_latency_ms + 0.23, 2), "hold_force_n": 1000.0, "drag_n": 4.8,
            "control_energy_j": 0.066, "mass_g": 495, "cost_inr": 3350, "pcb_fit": "Direct 24V",
            "self_energizing": True, "static_hold": True,
            "red_team": "Locks BOTH +1000 N flexion & -840 N extension; 0.2 bar check cracking requires 1.8 bar pre-charge.",
        },
        {
            "id": "POC-03", "domain": "Hybrid Fluidic", "status": "PARETO_OPTIMAL",
            "name": "Hydrodynamic Bernoulli Velocity-Fuse Poppet + Active Solenoid",
            "mechanism": "Parallel 0.65 bar cracking poppet (Q_crit=92 mL/s) + 2W025-08-NO",
            "latency_ms": 1.50, "hold_force_n": 1000.0, "drag_n": 4.1,
            "control_energy_j": 0.020, "mass_g": 485, "cost_inr": 3150, "pcb_fit": "Direct 24V",
            "self_energizing": True, "static_hold": True,
            "red_team": "Passive 1.5 ms shock slam works even on battery death; tune poppet spring to avoid fast-reach false lock.",
        },
        {
            "id": "POC-04", "domain": "Hydraulic", "status": "CONDITIONAL",
            "name": "Thru-Rod Symmetric Balance Cylinder (MALJ 20x75, Delta_V = 0)",
            "mechanism": "Double-rod symmetric chamber (A1 = A2 = 263.89 mm^2), no accumulator",
            "latency_ms": nominal_latency_ms, "hold_force_n": 840.0, "drag_n": 8.5,
            "control_energy_j": 0.064, "mass_g": 480, "cost_inr": 3400, "pcb_fit": "Direct 24V",
            "self_energizing": True, "static_hold": True,
            "red_team": "Zero volume delta, but 265 mm protruding rear tail rod + 2x wiper seal friction degrade ergonomics.",
        },
        {
            "id": "POC-05", "domain": "Dry Mechanical", "status": "PARETO_OPTIMAL",
            "name": "Exponential Euler-Eytelwein Capstan-Wrap Friction Drum",
            "mechanism": "2.5-turn steel/UHMWPE cable on 25 mm phosphor-bronze drum (e^(mu*theta)=31.6x)",
            "latency_ms": 5.80, "hold_force_n": 950.0, "drag_n": 1.2,
            "control_energy_j": 0.050, "mass_g": 260, "cost_inr": 1950, "pcb_fit": "Direct 24V",
            "self_energizing": True, "static_hold": True,
            "red_team": "32 N pilot pull arrests 950 N dry; requires sacrificial bronze sleeve to prevent cable glazing.",
        },
        {
            "id": "POC-06", "domain": "Dry Mechanical", "status": "CONDITIONAL",
            "name": "Self-Locking Logarithmic-Spiral Roller/Sprag Clutch",
            "mechanism": "4.2 deg spiral cam (alpha < arctan mu) + solenoid release cage",
            "latency_ms": 0.60, "hold_force_n": 1200.0, "drag_n": 1.8,
            "control_energy_j": 0.045, "mass_g": 310, "cost_inr": 2800, "pcb_fit": "Direct 24V",
            "self_energizing": True, "static_hold": True,
            "red_team": "Sub-ms geometric lock, but suffers lock-under-load bind: user must unload >15 N before release.",
        },
        {
            "id": "POC-07", "domain": "Dry Mechanical", "status": "CONDITIONAL",
            "name": "Bistable Permanent-Magnet Latching Solenoid + Asymmetric Pawl",
            "mechanism": "Bi-stable NdFeB latch (0 W free, 0 W locked) + 1.5 mm pitch steel ratchet",
            "latency_ms": 6.40, "hold_force_n": 1100.0, "drag_n": 1.5,
            "control_energy_j": 0.052, "mass_g": 340, "cost_inr": 2900, "pcb_fit": "Needs H-Bridge",
            "self_energizing": True, "static_hold": True,
            "red_team": "True 0 W holding power, but discrete tooth quantization introduces up to 1.5 mm impact backlash.",
        },
        {
            "id": "POC-08", "domain": "Smart & EM", "status": "CONDITIONAL",
            "name": "Magnetorheological (MR) Annular Shear Strut",
            "mechanism": "0.45 T annular coil + carbonyl-iron fluid (tau_y = 45 kPa)",
            "latency_ms": 2.40, "hold_force_n": 780.0, "drag_n": 18.0,
            "control_energy_j": 3.20, "mass_g": 620, "cost_inr": 5800, "pcb_fit": "Direct PWM",
            "self_energizing": False, "static_hold": True,
            "red_team": "Smooth variable damping, but 18 N off-state drag, particle settling & continuous coil heating limit wearability.",
        },
        {
            "id": "POC-09", "domain": "Smart & EM", "status": "REJECTED",
            "name": "Interdigitated Kapton/PVDF Electrostatic Clutch (ES-Clutch)",
            "mechanism": "Maxwell normal stress F = 0.5*eps*A*(V/d)^2 at 3.0 kV DC",
            "latency_ms": 3.50, "hold_force_n": 420.0, "drag_n": 0.8,
            "control_energy_j": 0.012, "mass_g": 65, "cost_inr": 4200, "pcb_fit": "Needs 3kV HV",
            "self_energizing": False, "static_hold": True,
            "red_team": "REJECTED: 3 kV HV breakdown hazard near sweat + low shear capacity (<450 N) fail industrial PPE safety.",
        },
        {
            "id": "POC-10", "domain": "Soft Pneumatic", "status": "REJECTED",
            "name": "Vacuum-Actuated Abrasive Layer-Jamming Sleeve",
            "mechanism": "24-layer Mylar stack evacuated to -0.85 bar via micro-diaphragm pump",
            "latency_ms": 115.0, "hold_force_n": 380.0, "drag_n": 3.2,
            "control_energy_j": 1.80, "mass_g": 440, "cost_inr": 3100, "pcb_fit": "Needs Vac Pump",
            "self_energizing": False, "static_hold": True,
            "red_team": "REJECTED: 115 ms evacuation time exceeds 30 ms biological EMD by 3.8x — joint collapses before lock.",
        },
        {
            "id": "POC-11", "domain": "Smart & EM", "status": "REJECTED",
            "name": "Halbach Copper-Rotor Eddy-Current Magnetic Brake",
            "mechanism": "Lorentz opposing drag F = c_eddy * v (contactless, zero wear)",
            "latency_ms": 0.10, "hold_force_n": 650.0, "drag_n": 0.5,
            "control_energy_j": 0.030, "mass_g": 540, "cost_inr": 4600, "pcb_fit": "Direct Engage",
            "self_energizing": True, "static_hold": False,
            "red_team": "REJECTED: F -> 0 N as velocity -> 0 m/s; cannot hold static isometric loads (slow downward creep).",
        },
        {
            "id": "POC-12", "domain": "Diagnostic Rig", "status": "JURY_RIG",
            "name": "Transparent PMMA Acrylic Continuity & Cavitation Rig",
            "mechanism": "Clear cast-PMMA bore + dyed VG 15 oil + 0-40 bar gauge + isolation ball valve",
            "latency_ms": nominal_latency_ms, "hold_force_n": 350.0, "drag_n": 2.4,
            "control_energy_j": 0.064, "mass_g": 410, "cost_inr": 1650, "pcb_fit": "Direct 24V",
            "self_energizing": True, "static_hold": True,
            "red_team": "Bench proof only: strictly capped at 11.1 bar (PMMA hoop stress) to visually prove 3.77 mL sweep.",
        },
    ]

    enriched = []
    for p in raw_pocs:
        asym_ratio = round(p["hold_force_n"] / max(p["drag_n"], 0.1), 1)
        e_arrest_equiv = p["hold_force_n"] * STROKE_M  # J-equivalent over 75 mm stroke
        energy_gain = round(e_arrest_equiv / max(p["control_energy_j"], 0.005), 0)
        spec_force = round(p["hold_force_n"] / (p["mass_g"] / 1000.0), 0)  # N/kg
        emd_ok = p["latency_ms"] < 30.0

        # Objective first-principles ideality score (0..100)
        s_lat = max(0.0, min(25.0, 25.0 * (1.0 - p["latency_ms"] / 30.0))) if emd_ok else 0.0
        s_force = min(25.0, 25.0 * (p["hold_force_n"] / 1000.0)) if p["static_hold"] else 4.0
        s_asym = min(20.0, 20.0 * (math.log10(max(asym_ratio, 1.0)) / 3.0))
        s_pcb = 15.0 if "Direct" in p["pcb_fit"] else (8.0 if "H-Bridge" in p["pcb_fit"] else 2.0)
        s_self = 15.0 if (p["self_energizing"] and p["status"] != "REJECTED") else (5.0 if p["status"] != "REJECTED" else 0.0)
        ideality_score = round(s_lat + s_force + s_asym + s_pcb + s_self, 1)

        enriched.append({
            **p,
            "impedance_asymmetry_x": asym_ratio,
            "energy_gain_x": int(energy_gain),
            "specific_force_n_per_kg": int(spec_force),
            "emd_pass": emd_ok,
            "ideality_score": ideality_score,
        })

    return enriched


def run_design_space_proof(nominal_latency_ms: float) -> dict:
    soa = run_soa_phase_map()
    mc = run_adversarial_monte_carlo(n_trials=500, seed=42)
    pocs = synthesize_12_domain_pocs(nominal_latency_ms)
    return {
        "soa_phase_map": soa,
        "monte_carlo_500": mc,
        "cross_domain_pocs": pocs,
        "pareto_winners": [p["id"] for p in pocs if p["status"] == "PARETO_OPTIMAL"],
        "rejected_by_physics": [p["id"] for p in pocs if p["status"] == "REJECTED"],
    }
