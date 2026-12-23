# Cortical Exosleeve — ASME V&V 40 Verified Hardware-as-Code Digital Twin


![Unified 0 to 50 ms Coupled Kill-Chain](portal/assets/coupled_kill_chain_hero.svg)

* **Interactive First-Principles PDE & Continuum Visual Lab (1D MoC Shockwave + 2D Bio-Heat IR + 3D C3D20R Slicer):** [https://pratkan.github.io/CORTICAL_EXOSLEEVE/pde_continuum_lab.html](https://pratkan.github.io/CORTICAL_EXOSLEEVE/pde_continuum_lab.html)

**Zero-pump hydrostatic upper-limb shock arrestor** engineered under an automated, tamper-evident CI verification pipeline (`REQ-01`–`REQ-26`) with cryptographic SHA-256 Merkle provenance and keyless Sigstore OIDC attestation.

* **Live Interactive Digital Twin & C++ WASM Sandbox:** [https://pratkan.github.io/CORTICAL_EXOSLEEVE/](https://pratkan.github.io/CORTICAL_EXOSLEEVE/)
* **Zero-Drift CI-Compiled Whitepaper (PDF):** [`portal/proofs/CORTICAL_EXOSLEEVE_PAPER.pdf`](https://pratkan.github.io/CORTICAL_EXOSLEEVE/proofs/CORTICAL_EXOSLEEVE_PAPER.pdf)
* **Printable Master V&V Dossier (27 REQs, 0 N/A leaks):** [`portal/proofs/CORTICAL_EXOSLEEVE_VV_DOSSIER.html`](https://pratkan.github.io/CORTICAL_EXOSLEEVE/proofs/CORTICAL_EXOSLEEVE_VV_DOSSIER.html)
* **Turnkey 3-Day Physical Bench SOP:** [`docs/GATE6_LAB_PROTOCOL.md`](docs/GATE6_LAB_PROTOCOL.md)
* **Manufacturing Release Pack (Track 3 / S4):** [`Gerbers v2.0 (ZIP)`](https://pratkan.github.io/CORTICAL_EXOSLEEVE/proofs/CORTICAL_EXOSLEEVE_GERBERS_V2P0.zip) &middot; [`4-Sheet CNC GD&T Pack (PDF)`](https://pratkan.github.io/CORTICAL_EXOSLEEVE/proofs/CORTICAL_EXOSLEEVE_CNC_GDT_PACK.pdf) &middot; [`Dual-Currency BOM`](hardware/manufacturing/bom/BOM_DUAL_CURRENCY_REV2.md) &middot; [`Rev 2 Split-Gain PCB ECO`](docs/REV2_PCB_ECO.md)

---

## 45-Second Technical Verification Scorecard

| Verification Pillar | Native CI Engine | Verified Deliverable | Status |
| :--- | :--- | :--- | :--- |
| **P1: Real Human Forearm sEMG** | `g++ -O3` (`firmware/core/tkeo.hpp`) | PhysioNet GRABMyo v1.1.0 multi-subject clinical sEMG benchmark | **PASS** |
| **P2: Foundry Silicon SPICE + PCB RLC** | `ngspice` + KiCad 9 extractor | Vendor `INA333`/`MCP6001`/`IRLZ44N` models + 2-layer copper parasitics | **PASS** |
| **P3: Independent 3D Continuum FEA** | CalculiX (`ccx`, `C3D20R`) | ASME V&V 20 fine-grid convergence **`GCI = 1.7438%`** (`< 2.0%`) | **PASS** |
| **P4: ASME V&V 40 Credibility Matrix** | Python provenance lock + Sigstore | `27/27` REQs verified, `0` `N/A` leaks, explicit Gate 6 deferral ledger | **PASS** |
| **P5: Formal Methods & WASM Parity** | `cbmc 6.6.0` + `ASan/UBSan` + `em++` | **`759/759`** CBMC properties, 100k fuzz, `7,792 B` WASM (`max diff 3.19e-7`) | **PASS** |
| **M3: Buckingham Pi & Zero-Drift PDF** | NumPy LHS + `tectonic 0.17.0` | 10,000-design atlas (**`4.73%`** feasible island) + auto-compiled IEEE PDF | **PASS** |
| **M4: Spec-Consistency CI Linter** | `lint_spec_consistency.py` | Zero `proofs/`-to-portal SHA drift, zero stale Rev 1 leaks | **PASS** |
| **S4: Manufacturing Release Pack** | `kicad-cli 9.0` + DXF R12 + Matplotlib | Live `v1.1` Gerbers/CPL/BOM ZIP, 3 CNC DXFs (`MFG-01..03`), 4-sheet GD&T PDF, dual INR/USD planning BOM | **PASS (v1.1 + ECO)** |
| **Gate 6: Live Silicon & Hydraulic Bench** | ESP32-S3 + `MAL 20x75` + `2W-040-08-NO` | Honestly deferred to physical lab bench ([3-Day SOP](docs/GATE6_LAB_PROTOCOL.md)) | **STAGED (6A READY)** |

---

## Five Real Revision 1 Defects Exposed & Killed by CI

* **`KILL-01` (Real Human sEMG):** Dry-electrode lift-off impulses falsely locked Rev 1 -> mitigated via SENIAM contact interlock (`<= 8.3 uV` RTI) + 50 ms hard / 20 ms soft blanker in `TkeoDetectorV2`.
* **`KILL-02` (Foundry SPICE):** Single-stage `99x` `INA333` gain saturated under `+/-150 mV` electrode DC offset -> mitigated via split-gain (`R1 = 24.9 kOhm`, `G1 ~ 5x`) + AC-coupled `MCP6001`.
* **`KILL-03` (Foundry SPICE + KiCad RLC):** Excessive gate-drive impedance slowed `IRLZ44N` Miller transition -> mitigated via `R6 = 4.7 kOhm`, `R9 = 10 kOhm`, and `5 W` Zener flyback clamp.
* **`KILL-04` (CalculiX `C3D20R` FEA):** Orthotropic FDM `PETG-CF` clevis delaminated at `1,548 N` (`SF < 1.0x`) -> replaced with isotropic CNC `6061-T6` aluminum (`SF > 5.0x`).
* **`KILL-05` (CBMC Formal Proof):** IEEE-754 `NaN` bypassed `fabs(x) >= limit` and permanently latched biquads -> resolved with pre-filter `is_finite_f32()` guard and deterministic self-healing (`759/759` CBMC pass).

---

## Repository Structure

* `firmware/core/tkeo.hpp` — Production C++ zero-heap TKEO DSP shared bit-identically across ESP32-S3, native `g++`, `CBMC`, and browser `WASM`.
* `hardware/` — KiCad 9 schematics/PCB (`CORTICAL_EXOSLEEVE.kicad_sch/.kicad_pcb`) and parametric CAD generators.
* `verification/` — Native CI verification runners (`dsp/`, `spice/`, `fea/`, `physics/`, `formal/`, `vv40/`, `hil/`).
* `paper/` — Zero-drift LaTeX manuscript (`cortical_exosleeve_vv40.tex`) bound to `generated_metrics.tex` and compiled by `tectonic`.
* `docs/GATE6_LAB_PROTOCOL.md` — Turnkey 3-day hardware bring-up protocol (`Gate 6A` USB-only silicon -> `Gate 6B` `ISO VG 8` load bench).
