# CORTICAL EXOSLEEVE — Gate 6 Turnkey 3-Day Physical Bring-Up Protocol

**Objective:** Close the four physical phenomena explicitly deferred by the ASME V&V 40 Credibility Matrix (`VV40-08`):
1. Off-board dry-electrode skin-lead EMI under `24 V` solenoid flyback
2. Real `95A PU` U-cup + `PTFE` backup ring extrusion/weeping at `31.83 bar`
3. True entrained air void fraction after submerged bleed (`< 0.92%` slip cliff)
4. Plunger stiction dispersion and human forearm cuff compliance

---

## Day 1 — Gate 6A: Live Silicon & Electronics Anchor (USB-Only, 24 V DISCONNECTED)

> **HARD SAFETY INTERLOCK:** Keep the `11.1 V` LiPo pack and `24 V` boost rail **physically disconnected** throughout Day 1.

### 1.1 Soldered Rev 1 PCB Pre-Flight Reworks
Verify on your soldered 2-layer PCB before powering over USB:
* **Mandatory Gate-Drive & AAF Reworks (`KILL-03`):**
  * `R6 = 4.7 kOhm` (controls `Q1` IRLZ44N turn-on/Miller plateau transition)
  * `R9 = 10.0 kOhm` (sets anti-aliasing low-pass corner to `159 Hz`)
* **Recommended Rev 2 AFE Parity (`KILL-02`):** If testing dry electrodes with high DC offset (`> 100 mV`), swap `R1` to `24.9 kOhm` (`G1 ~ 5x`) and AC-couple into `MCP6001`.
* **Continuity & Pin Verification:** Confirm with multimeter continuity mode:
  * `J3 Pin 5` (`VALVE_PWM`) -> `GPIO 2` (confirm against DevKitC-1 silkscreen)
  * `J1 Pin 4` (`sEMG_ANALOG`) -> `GPIO 4` (`ADC1_CH3`)
  * `R8 (10 kOhm)` pulls `VALVE_PWM` HIGH at boot -> `Q2` (`PN2222A`) ON -> `Q1` (`IRLZ44N`) Gate pulled `< 0.2 V` OFF (**fail-safe 0 W open valve**).

### 1.2 Flash & Capture Live Silicon Telemetry
1. Verify bit-exact header parity: `firmware/esp32s3_gate6a_silicon_bench/tkeo.hpp` matches `firmware/core/tkeo.hpp` (`INVERTING_DRIVER = true`).
2. Flash `firmware/esp32s3_gate6a_silicon_bench/esp32s3_gate6a_silicon_bench.ino` and open Serial Monitor at **115200 baud**.
3. Send **`G`** (Slow Multimeter Gate Check) while probing `Q1` (`IRLZ44N`) Gate Pin 1 relative to `GND`:
   * **Idle / Boot:** `< 0.2 V` (PASS `< 0.8 V`)
   * **100% Kick (`3 s` test hold):** `~5.0 V` (PASS `>= 4.2 V`)
   * **38% `20 kHz` Hold:** `~1.9 V` DC average (PASS `1.4 V - 2.4 V`)
4. Short `J2` sEMG differential inputs to `J2 Pin 1` (`V_REF`) and send **`B`** to log real Xtensa WCET (`us/sample`), `KILL-05` `NaN` recovery (`ms`), and `INA333` shorted-input noise floor (`uV_rms` RTI).
5. Ingest live silicon data into the provenance pipeline:

```bat
python verification\hil\ingest_gate6a_silicon.py --json "<PASTE_SERIAL_JSON_LINE>" --boot-v 0.08 --kick-v 4.96 --hold-v 1.91
```

---

## Day 2 — Gate 6B Mechanical Assembly, Reverse-Port Plumbing & Submerged Bleed

### 2.1 Verified Rev 2 Mechanical Hardware Checklist (Zero Rev 1 Substitutions)
* **Hydraulic Strut:** Threaded-cap `MAL 20x75` aluminum barrel upgraded with **`95A PU` U-cup seals + `PTFE` anti-extrusion backup rings** (verify groove depth at seal counter).
* **Structural Clevis (`KILL-04`):** Isotropic **CNC `6061-T6` aluminum** clevis + `SI8TK` spherical rod end (zero FDM `PETG-CF` on primary shear load path).
* **Solenoid Valve:** **`2W-040-08-NO`** (`4.0 mm` orifice, Normally Open, brass) — *do not substitute legacy `2.5 mm` `2W025-08-NO` (`sigma_c = 0.403` cavitation cliff)*.
* **High-Pressure Lines:** Short crimped `1/4"` **`SAE 100R7`** braided hoses (`R_min >= 50 mm`) + BSPP swivels + Dowty bonded washers (*zero pneumatic PU push-in fittings*).
* **Working Fluid:** **`ISO VG 8`** light mineral hydraulic oil (`8 cSt`, `1.38 N*m` whip drag at `250 deg/s`).
* **Micro-Accumulator:** `10 mL` spring-preloaded accumulator (`~2.0 bar` gauge precharge) teed onto the low-pressure **Rod-End** return line.

### 2.2 Reverse-Port Plumbing & Submerged Air Purge (`< 0.92%` Air Cliff)
1. Plumb the high-pressure **Cap-End** of `MAL 20x75` into **Port 2 (`OUT`)** of `2W-040-08-NO` (reverse-ported against the body arrow so `31.83 bar` reinforces plunger seating).
2. Submerge open fittings and fill reservoir under `ISO VG 8` in a clean tray; stroke piston slowly **15 full cycles** until zero micro-bubbles exit the return line, then torque the final Dowty joint submerged.
3. Confirm manual unpowered stroke drag is smooth (`< 5 N`) and the accumulator visibly sweeps `~3.77 mL` across full `75 mm` travel.

---

## Day 3 — Gate 6B Instrumented Load Trials (`T1`-`T4`) & Portal Promotion

1. Connect the `24 V` boost rail (`1000 uF` bulk cap + `1N5355B` `5 W` Zener flyback clamp) and flash `firmware/esp32s3_peak_hold_hil/esp32s3_peak_hold_hil.ino` with `INVERTING_DRIVER = true`.
2. **Trial `T1` (Plunger Closure Inflection):** Send **`P`** (`Pulse + ADC Trace`) and verify plunger-closure current dip lands in **`< 8.5 ms`** (RK4 prediction: `7.22-8.07 ms`).
3. **Trials `T2`-`T3` (Deadweight Static Arrest):** Mount strut vertically, send **`H`** (`10 s` Peak-and-Hold lock), apply `490.5 N` (`50 kg`) then `1,000 N` (`2:1` lever), and log dial-gauge axial slip (`<= 0.50 mm`), coil peak temperature, and zero seal/thread weeping.
4. **Trial `T4` (EMI & Thermal Cycling):** Attach `30 cm` forearm sEMG leads, fire 10 consecutive `24 V` lock pulses, and verify zero false re-triggers from flyback EMI and skin-facing case temp `< 41.0 C` (`IEC 60601-1`).
5. Record measurements in `verification/hil/bench_measurements_live.csv` and promote the live portal badge from `TEMPLATE_DRY_RUN` to **`LIVE_BENCH_HARDWARE_VERIFIED`**:

```bat
python verification\hil\ingest_bench_data.py
python verification\vv40\build_vv40_master_rollup.py
git add verification/hil/bench_measurements_live.csv proofs portal/proofs
git commit -m "data(gate6): ingest measured ESP32-S3 silicon and hydraulic bench trials"
git push origin main
```
