import json
import math
import re
from pathlib import Path

SCH_PATH = Path("hardware/pcb/CORTICAL_EXOSLEEVE.kicad_sch")


def parse_eng_value(raw: str, is_cap: bool = False) -> tuple[float | None, str | None]:
    s = raw.strip().split("/")[0].strip()
    m = re.match(r"^([0-9]*\.?[0-9]+)\s*([pPnNuUµμmMkKM]?)", s)
    if not m:
        return None, f"Unparseable value '{raw}'"
    num = float(m.group(1))
    unit = m.group(2)
    if is_cap and unit in ("k", "K", "M"):
        return None, f"Non-capacitive unit '{raw}' on capacitor (typo for 100nF/1nF?)"
    scale = {
        "": 1.0,
        "p": 1e-12, "P": 1e-12,
        "n": 1e-9,  "N": 1e-9,
        "u": 1e-6,  "U": 1e-6, "µ": 1e-6, "μ": 1e-6,
        "m": 1e-3,  "M": 1e-3 if is_cap else 1e6,
        "k": 1e3,   "K": 1e3,
    }.get(unit, 1.0)
    return num * scale, None


def extract_schematic_bom(sch_text: str) -> tuple[dict[str, str], list[str]]:
    bom: dict[str, str] = {}
    warnings: list[str] = []
    for chunk in sch_text.split("(lib_id ")[1:]:
        r_m = re.search(r'property "Reference" "([^"]+)"', chunk)
        v_m = re.search(r'property "Value" "([^"]+)"', chunk)
        if not r_m or not v_m:
            continue
        ref, val = r_m.group(1), v_m.group(1)
        if ref.startswith("#"):
            continue
        bom[ref] = val
        if ref.startswith("C"):
            _, err = parse_eng_value(val, is_cap=True)
            if err:
                warnings.append(f"{ref}: {err}")
    return bom, warnings


def compile_netlists() -> dict:
    sch_text = SCH_PATH.read_text(encoding="utf-8")
    bom, bom_warnings = extract_schematic_bom(sch_text)

    r1_ohms, _ = parse_eng_value(bom.get("R1", "1.02k"))
    r1_ohms = r1_ohms or 1020.0
    ina_gain = 1.0 + (100000.0 / r1_ohms)

    r_vref_top, _ = parse_eng_value(bom.get("R2", "10k"))
    r_vref_bot, _ = parse_eng_value(bom.get("R3", "10k"))
    r_vref_top = r_vref_top or 10000.0
    r_vref_bot = r_vref_bot or 10000.0

    r_aaf, _ = parse_eng_value(bom.get("R4", "10k"))
    r_aaf = r_aaf or 10000.0
    c_aaf, _ = parse_eng_value(bom.get("C4", "100nF"), is_cap=True)
    if c_aaf is None:
        c_aaf = 100e-9  # Fallback when C4 has '1k' schematic typo

    c_bulk, _ = parse_eng_value(bom.get("C3", "1000uF"), is_cap=True)
    c_bulk = c_bulk or 1000e-6

    r_base, _ = parse_eng_value(bom.get("R6", "1k"))
    r_pull, _ = parse_eng_value(bom.get("R7", "1k"))
    r_base = r_base or 1000.0
    r_pull = r_pull or 1000.0

    # 1. Schematic-Coupled Analog Front-End Netlist (U2=INA333, U5=MCP6001, R1, R2-R4, C4)
    afe_cir = f'''* AUTO-GENERATED FROM hardware/pcb/CORTICAL_EXOSLEEVE.kicad_sch
* Components: U2={bom.get('U2','INA333')}, R1={bom.get('R1','1.02k')} (G={ina_gain:.2f}), U5={bom.get('U5','MCP6001')}, R4={bom.get('R4','10k')}, C4={bom.get('C4','1k')}

V_3V3   v3v3 0 DC 3.3

* U5 (MCP6001-OT) Buffered 1.65V Virtual Ground (V_REF) via R2/R3 Divider
R2      v3v3 vref_div {r_vref_top}
R3      vref_div 0    {r_vref_bot}
B_U5    v_ref 0 V = min(max(v(vref_div), 0), 3.3)

* Differential sEMG AC Stimulus (1V AC for Bode, referenced to V_REF)
V_semg  semg_p v_ref DC 0 AC 1
V_refin semg_n v_ref DC 0

* U2 (INA333xxDGK) Instrumentation Amplifier with Gain G = 1 + 100k / R1 ({r1_ohms} Ohm)
R1      rg1 rg2 {r1_ohms}
B_U2    ina_out 0 V = min(max(v(v_ref) + {ina_gain:.4f} * (v(semg_p) - v(semg_n)), 0), 3.3)

* Anti-Aliasing RC Low-Pass Filter (R4={r_aaf} Ohm, C4={c_aaf} F) -> sEMG_ANALOG
R4      ina_out semg_analog {r_aaf}
C4      semg_analog 0 {c_aaf}

.ac dec 100 1 10k
.control
  set wr_singlescale
  set wr_vecnames
  run
  wrdata verification/spice/afe_bode.txt vdb(semg_analog) vp(semg_analog)
  quit
.endc
.end
'''
    Path("verification/spice/generated_afe.cir").write_text(afe_cir, encoding="utf-8")

    # 2. Schematic-Coupled Power & Valve Driver Netlist (C3, Q1=IRLZ44N, Q2=PN2222A, D1=UF4007, D2=1N5355B)
    drv_cir = f'''* AUTO-GENERATED FROM hardware/pcb/CORTICAL_EXOSLEEVE.kicad_sch
* Components: C3={bom.get('C3','1000uF')}, Q1={bom.get('Q1','IRLZ44N')}, Q2={bom.get('Q2','PN2222A')}, D1={bom.get('D1','UF4007')}, D2={bom.get('D2','1N5355B')}

.model D_UF4007   D(IS=1e-9 RS=0.05 N=1.8 BV=1000 TT=50n CJO=17p)
.model D_1N5355B  D(IS=1e-9 RS=0.2 BV=18.0 IBV=10m)
.model Q_PN2222A  NPN(IS=14.34f BF=255.9 VAF=74.03 IKF=0.2847 RB=10 RC=1 CJC=7.306p CJE=22.01p TF=411.1p)
.model M_IRLZ44N  NMOS(LEVEL=1 VTO=1.8 KP=45 RD=0.012 RS=0.008 CBD=1.2n CBS=1.2n)

* U3 (+5V Rail) & U4 (+24V MT3608 Current-Limited Boost Rail + C3 Reservoir Cap)
V_5V    v5v  0 DC 5.0
B_U4    0 v24 I = min(max((24.0 - v(v24)) / 0.35, 0), 0.65)
C3      v24  0 {c_bulk}

* ESP32-S3 VALVE_PWM Signal (Idle HIGH 3.3V, Active-LOW 4ms overdrive pulse at t=2ms)
V_pwm   valve_pwm 0 PULSE(3.3 0 2m 10n 10n 4m 20m)

* Q2 (PN2222A) Active-LOW Level Shifter
R6      valve_pwm q2_b {r_base}
Q2      q1_g q2_b 0 Q_PN2222A
R7      v5v  q1_g {r_pull}

* Q1 (IRLZ44N) Low-Side Power MOSFET + 50 nH PCB Trace Inductance
M_Q1    drain q1_g 0 0 M_IRLZ44N
L_trace drain j4_lo 50n

* J4 (HYDRAULIC_VALVE 2V025-08: 22.15 Ohm, 120 mH)
R_J4      v24    j4_mid 22.15
V_isense  j4_mid j4_l   0
L_J4      j4_l   j4_lo  120m

* D1 (UF4007) + D2 (1N5355B 18V 5W Zener) Active Flyback Clamp
D1        j4_lo     clamp_mid D_UF4007
V_zsense  clamp_mid clamp_z   0
D2        v24       clamp_z   D_1N5355B

.tran 5u 12m

.control
  set wr_singlescale
  set wr_vecnames
  run
  wrdata verification/spice/valve_waveform.txt v(valve_pwm) v(q1_g) v(drain) v(v24) i(V_isense) i(V_zsense)
  quit
.endc
.end
'''
    Path("verification/spice/generated_driver.cir").write_text(drv_cir, encoding="utf-8")

    meta = {
        "source_schematic": str(SCH_PATH),
        "extracted_bom": bom,
        "ina333_gain_vv": round(ina_gain, 2),
        "ina333_gain_db": round(20.0 * math.log10(ina_gain), 2),
        "c3_bulk_uf": round(c_bulk * 1e6, 1),
        "bom_warnings": bom_warnings,
    }
    Path("proofs").mkdir(exist_ok=True)
    Path("proofs/schematic_bom_audit.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    return meta


if __name__ == "__main__":
    print(json.dumps(compile_netlists(), indent=2))
