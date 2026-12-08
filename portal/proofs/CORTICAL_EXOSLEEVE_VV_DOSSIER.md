# CORTICAL EXOSLEEVE — AUTOMATED HARDWARE-AS-CODE V&V ENGINEERING DOSSIER

- **Generated:** `2026-12-08 17:52 UTC`
- **Commit SHA:** `LOCAL_DEV` | **Merkle Root:** `PENDING_CI_RUN...` | **Rekor Log:** `PENDING_CI_RUN`
- **Master Verification Score:** **14/14 Requirements PASS** (Gates 1, 2, 3, 4A, 4B, 4C, 4D, 5B)
- **Global Sensitivity Budget:** `20,480` vectorized multiphysics evaluations (Saltelli/Jansen Sobol + OAT Tornado)
- **Live Interactive Digital Twin:** https://pratkan.github.io/CORTICAL_EXOSLEEVE/

## 1. Master Requirements Verification & Traceability Matrix (Gates 1–5B)

| Req ID | Verification Gate | Subsystem | Requirement | Verified Result | Margin / Insight | Status |
|---|---|---|---|---|---|---|
| REQ-01 | GATE-01 (KiCad 9) | 2-Layer Control PCB | Zero ERC & DRC copper/schematic violations | 0 ERC / 0 DRC | Zero defects | **PASS** |
| REQ-02 | GATE-02 (ngspice AFE) | sEMG Anti-Aliasing Filter | 1st-order RC cutoff at 159.15 Hz ± 5% (R9=10k, C4=100nF) | 159.15 Hz | 3.1× below 500 Hz Nyquist | **PASS** |
| REQ-03 | GATE-03 (ngspice Driver) | High-Z Boot Fail-Safe | IRLZ44N V_GS < 0.8 V during ESP32 boot (R8=10k pull-up) | 0.08 V | Fail-open safe | **PASS** |
| REQ-04 | GATE-04A (SciPy SOA) | 144-Pt Viscosity × Voltage SOA | Lock latency < 30.0 ms human EMD across 5–45 cSt × 12–28 V | 100.0% Safe (6.27–19.97 ms) | ≥10 ms EMD headroom | **PASS** |
| REQ-05 | GATE-04A (500-Trial MC) | Purged Hydraulic Stiffness | ≥99% survival (≤0.50 mm slip) for submerged bleed (≤0.8% air) | 100.0% Pass (P99 slip 0.404 mm) | Critical air limit 0.92% | **PASS** |
| REQ-06 | GATE-04B (Core 0 DSP) | Discrete TKEO vs. 25 ms RMS | Onset detect ≤ 4.0 ms with 0 false triggers under 50 Hz EMI | TKEO 1.0 ms vs RMS 16.0 ms (0 false) | 15.0 ms faster than RMS | **PASS** |
| REQ-07 | GATE-04B (Water Hammer) | Dynamic Impact Pressure | Joukowsky peak < 10.0 MPa (95A PU U-cup + PTFE backup) | 5.08 MPa (Static 2.43 MPa) | 1.97× dynamic seal SF | **PASS** |
| REQ-08 | GATE-04B (Biomechanics) | Elbow Hyperextension Arrest | Arrest < 15° clinical (< 8° w/ r=65 mm clevis) vs. 40 ms EMD arm | 11.04° base / 5.04° opt vs 87.01° bare | 87.3% reduction | **PASS** |
| REQ-09 | GATE-04B (Thermal) | 100-Cycle Coil Endurance | Peak-and-Hold winding temp < 85 °C @ 35 °C ambient (Class-B 130 °C) | 45.8 °C vs 98.3 °C (24V cont) | 83.2% coil power saved | **PASS** |
| REQ-10 | GATE-04C (Lamé/Fatigue) | MAL20 Barrel & 6061-T6 Manifold | Yield SF ≥ 3.0× and Modified Goodman 10^7-cycle SF ≥ 1.8× | Barrel 4.39×/2.16× | Manifold 7.85×/3.07× | Infinite-life fatigue safe | **PASS** |
| REQ-11 | GATE-04C (Buckling/Pins) | Ø8 mm Rod & M8 10.9 Clevis | Johnson buckling SF ≥ 5.0× & M8 double-shear SF ≥ 10× (M5 fails) | Rod 12.37× | M8 26.41× vs M5 0.33× | M5 flaw eliminated | **PASS** |
| REQ-12 | GATE-04D (EM Saturation) | Saturated Plunger + Back-EMF Cusp | Saturated lock < 10 ms & detectable seat-hit current inflection | 8.07 ms (Dip -6.0 mA @ 6.84 ms) | Bench T2 oscilloscope signature | **PASS** |
| REQ-13 | GATE-04D (Power Surge) | MT3608 5 Hz Rail & 1N5355B Zener | 1000 µF rail ≥ 20 V, V_DS < 50 V, 5W Zener Tj < 120 °C | Rail 22.9 V (22µF: 13.6 V) | V_DS 45.16 V | Tj 54.5 °C | 1W glass Zener shatter avoided | **PASS** |
| REQ-14 | GATE-05B (Global Sobol) | 20,480-Run Variance Attribution | Dominant design drivers identified across all 3 system KPIs | Lat: 24V Boost Rail (V) (53.0%) | Defl: Elbow Strut Moment Arm (34.9%) | Tolerance budget locked | **PASS** |

## 2. Global Sobol Variance Attribution & OAT Tornado Sensitivity

Nominal Design Point: **Lock Latency = `7.97 ms`** | **Elbow Arrest = `11.45°`** | **Water-Hammer Peak = `5.167 MPa`**

### Total Lock Latency (ms) — Limit: < 30.0 ms (Target < 12 ms)

| Parameter | Tolerance Sweep | OAT Low → High | Swing Span | Sobol First-Order ($S_1$) | Sobol Total-Order ($S_T$) |
|---|---|---|---|---|---|
| 24V Boost Rail (V) | 19.0 → 26.0 V | 9.77 → 7.52 ms | **2.25 ms** | 63.5% | 53.0% |
| Oil Viscosity (cSt) | 8.0 → 35.0 cSt | 7.57 → 9.32 ms | **1.75 ms** | 13.1% | 34.1% |
| Coil Resistance / Temp (Ω) | 20.0 → 29.0 Ω | 7.77 → 8.92 ms | **1.15 ms** | 9.4% | 20.5% |
| 24V Bulk Capacitor (µF) | 330.0 → 3300.0 µF | 8.02 → 7.97 ms | **0.05 ms** | 0.1% | 0.0% |
| Entrained Air Volume (%) | 0.05 → 0.85 % | 7.97 → 7.97 ms | **0.0 ms** | 0.0% | 0.0% |
| Cuff & Tissue Stiffness | 120.0 → 280.0 N/mm | 7.97 → 7.97 ms | **0.0 ms** | 0.0% | 0.0% |
| Elbow Strut Moment Arm | 48.0 → 68.0 mm | 7.97 → 7.97 ms | **0.0 ms** | 0.0% | 0.0% |
| Shock Impact Torque (N·m) | 38.0 → 68.0 N·m | 7.97 → 7.97 ms | **0.0 ms** | 0.0% | 0.0% |

### Elbow Arrest Deflection (°) — Limit: < 15.0° Clinical (< 8° Opt)

| Parameter | Tolerance Sweep | OAT Low → High | Swing Span | Sobol First-Order ($S_1$) | Sobol Total-Order ($S_T$) |
|---|---|---|---|---|---|
| Cuff & Tissue Stiffness | 120.0 → 280.0 N/mm | 14.334 → 7.505 ° | **6.829 °** | 37.5% | 34.3% |
| Elbow Strut Moment Arm | 48.0 → 68.0 mm | 13.805 → 7.19 ° | **6.615 °** | 30.1% | 34.9% |
| Shock Impact Torque (N·m) | 38.0 → 68.0 N·m | 8.246 → 14.651 ° | **6.405 °** | 44.8% | 32.9% |
| 24V Boost Rail (V) | 19.0 → 26.0 V | 12.136 → 11.311 ° | **0.825 °** | 3.3% | 2.1% |
| Oil Viscosity (cSt) | 8.0 → 35.0 cSt | 11.326 → 11.945 ° | **0.619 °** | 0.4% | 1.3% |
| Entrained Air Volume (%) | 0.05 → 0.85 % | 11.322 → 11.729 ° | **0.407 °** | 0.4% | 0.2% |
| Coil Resistance / Temp (Ω) | 20.0 → 29.0 Ω | 11.387 → 11.786 ° | **0.399 °** | 0.0% | 0.8% |
| 24V Bulk Capacitor (µF) | 330.0 → 3300.0 µF | 11.466 → 11.45 ° | **0.016 °** | 0.0% | 0.0% |

### Water-Hammer Peak (MPa) — Limit: < 10.0 MPa (95A PU Seal)

| Parameter | Tolerance Sweep | OAT Low → High | Swing Span | Sobol First-Order ($S_1$) | Sobol Total-Order ($S_T$) |
|---|---|---|---|---|---|
| Shock Impact Torque (N·m) | 38.0 → 68.0 N·m | 3.738 → 6.597 MPa | **2.858 MPa** | 100.0% | 77.1% |
| Elbow Strut Moment Arm | 48.0 → 68.0 mm | 5.676 → 4.07 MPa | **1.605 MPa** | 25.9% | 22.7% |
| Cuff & Tissue Stiffness | 120.0 → 280.0 N/mm | 4.96 → 5.581 MPa | **0.62 MPa** | 2.3% | 4.7% |
| 24V Boost Rail (V) | 19.0 → 26.0 V | 5.305 → 5.138 MPa | **0.167 MPa** | 3.4% | 1.2% |
| Oil Viscosity (cSt) | 8.0 → 35.0 cSt | 5.141 → 5.267 MPa | **0.126 MPa** | 0.1% | 0.7% |
| Entrained Air Volume (%) | 0.05 → 0.85 % | 5.209 → 5.117 MPa | **0.093 MPa** | 0.0% | 0.2% |
| Coil Resistance / Temp (Ω) | 20.0 → 29.0 Ω | 5.153 → 5.235 MPa | **0.082 MPa** | 0.0% | 0.5% |
| 24V Bulk Capacitor (µF) | 330.0 → 3300.0 µF | 5.17 → 5.167 MPa | **0.003 MPa** | 0.0% | 0.0% |

## 3. Key Tolerance & Manufacturing Takeaways

1. **Joint Rigidity Bottleneck:** `Elbow Strut Moment Arm` (`S_T = 34.9%`) and `Cuff & Tissue Stiffness` (`S_T = 34.3%`) account for the vast majority of elbow arrest variance—validating the `+12 mm` offset clevis (`r = 65 mm`) + bony-landmark cuff anchor upgrade.
2. **Latency Control:** `24V Boost Rail (V)` (`S_T = 53.0%`) and `Oil Viscosity (cSt)` (`S_T = 34.1%`) dominate valve closure speed—validating the `24 V` overdrive rail and `1000 µF` bulk energy reservoir.
3. **Seal Pressure Safety:** `Shock Impact Torque (N·m)` (`S_T = 77.1%`) and `Elbow Strut Moment Arm` (`S_T = 22.7%`) govern water-hammer peak stress—kept safely below the `10.0 MPa` 95A PU + PTFE seal ceiling across the entire design envelope.
