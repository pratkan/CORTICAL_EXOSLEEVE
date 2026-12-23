# Rev 2 PCB Engineering Change Order (`REV2_PCB_ECO`)

Baseline frozen at tag **`v1.0-soldered-bench`** (`af8e973`).

## 1. Current Verified Schematic State (`v1.1` Soldered-Parity Gerbers)

Values read directly from `hardware/pcb/CORTICAL_EXOSLEEVE.kicad_sch`:
* `R6 = 4.7k` — PN2222A base resistor (**updated; matches Rev 2 spec**)
* `R9 = 10k` + `C4 = 100 nF` — `159.15 Hz` anti-aliasing RC pole (**updated; matches Rev 2 spec**)
* `R1 = 1.02k` — INA333 gain resistor ($G = 1 + 100/1.02 = 99.04\,\text{V/V}$), **intentionally retained on `v1.1`**
* `U5 = MCP6001-OT` — currently wired as the `1.65 V` `/V_REF` buffer (pins 1 & 4 tied to `/V_REF`)
* `/AGND ` trailing whitespace — `sch: False | pcb: True` (auto-clears on next KiCad `F8` Update PCB from Schematic)

> **Critical EE Warning:** Do **NOT** change `R1` from `1.02k` to `24.9k` on `v1.1` alone. Doing so drops INA333 gain from `99.04 V/V` to `5.02 V/V` ($1 + 100/24.9$). `R1 = 24.9k` only works after adding the AC-coupled second gain stage below.

## 2. Mandatory KiCad 9 Edits for `v2.0` Split-Gain PCB Spin

1. **Add `U6` (`MCP6001-OT`, SOT-23-5)** — or swap `U5` for dual `MCP6002` — powered from `+3.3 V` / `/AGND` with `100 nF` local decoupling.
2. **Lower INA333 Stage-1 gain:** change `R1` from `1.02k` to **`24.9k` (1%)** ($G_1 = 5.02\,\text{V/V}$), giving headroom for `+/-300 mV` DC electrode offsets without saturating `U2`.
3. **Add AC-coupled Stage-2 gain (`~20 V/V`):** series DC-blocking cap + feedback divider biased around `/V_REF` (`1.65 V`) feeding `R9 = 10k` / `C4 = 100 nF` into `sEMG_ANALOG` (`ADC1_CH0`).
4. **Sync PCB (`F8`) & clear `/AGND `:** verifies trailing-space net label cleanup and refills copper pours (`B`).
5. **Enforce custom clearances (`.kicad_dru`):**
   * `Net-(D2-K)` and `+24V` clearance `>= 0.35 mm`
   * `+24V`, `+11.1V_SW`, `/PGND` minimum trace width `>= 0.50 mm`
   * `sEMG_ANALOG` vs. `VALVE_PWM` clearance `>= 0.50 mm`
6. **Optional local InteractiveHtmlBom:** export interactively via KiCad 9 plugin manager (CI exports native Gerbers, Excellon drill, CPL CSV, KiCad BOM CSV, and Schematic PDF headlessly via `kicad-cli 9.0`).

## 3. Manufacturing Hold-Point (CAD Geometry)

Before machining or printing arm cuffs, reconcile the cuff ID and strut retracted-length delta flagged on Sheet 3 of `CORTICAL_EXOSLEEVE_CNC_GDT_PACK.pdf` (`cad_manifest.json` `86/64 mm` vs. `ASSEMBLY_PARAMS` `92/76 mm`). Structural clevis (`MFG-02`) and manifold (`MFG-01`) **must** be CNC `6061-T6` aluminum; `PETG-CF` is restricted to non-structural cuffs (`KILL-04`).
