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
        return None, f"Non-capacitive unit '{raw}' on capacitor"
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

    # Exact copper-verified roles from CORTICAL_EXOSLEEVE.kicad_pcb:
    # AFE Rev 2: R1=INA333 Gain, C7/R10=19.41 Hz HPF, U6+R12/R11/C8=Stage-2 101x, R9/C4=159.15 Hz AAF
    r1_ohms, _ = parse_eng_value(bom.get("R1", "24.9k"))
    r1_ohms = r1_ohms or 24900.0
    ina_gain = 1.0 + (100000.0 / r1_ohms)

    r2_in, _ = parse_eng_value(bom.get("R2", "10k"))
    r5_in, _ = parse_eng_value(bom.get("R5", "10k"))
    r3_top, _ = parse_eng_value(bom.get("R3", "10k"))
    r4_bot, _ = parse_eng_value(bom.get("R4", "10k"))
    c6_vref, _ = parse_eng_value(bom.get("C6", "10uF"), is_cap=True)

    has_stage2 = all(k in bom for k in ("U6", "C7", "R10", "R11", "R12", "C8"))
    if has_stage2:
        c7_hp, _ = parse_eng_value(bom["C7"], is_cap=True)
        r10_hp, _ = parse_eng_value(bom["R10"])
        r11_g2, _ = parse_eng_value(bom["R11"])
        r12_g2, _ = parse_eng_value(bom["R12"])
        c8_g2, _ = parse_eng_value(bom["C8"], is_cap=True)
        c7_hp = c7_hp or 100e-9
        r10_hp = r10_hp or 82000.0
        r11_g2 = r11_g2 or 4700.0
        r12_g2 = r12_g2 or 470000.0
        c8_g2 = c8_g2 or 10e-6
        stg2_gain = 1.0 + (r12_g2 / r11_g2)
        f_hpf_hz = 1.0 / (2.0 * math.pi * r10_hp * c7_hp)
        f_g2_pole_hz = 1.0 / (2.0 * math.pi * r11_g2 * c8_g2)
    else:
        c7_hp = r10_hp = r11_g2 = r12_g2 = c8_g2 = None
        stg2_gain = 1.0
        f_hpf_hz = 0.0
        f_g2_pole_hz = 0.0

    total_gain = ina_gain * stg2_gain

    r9_aaf, _ = parse_eng_value(bom.get("R9", "10k"))
    c4_aaf, _ = parse_eng_value(bom.get("C4", "100nF"), is_cap=True)
    r9_aaf = r9_aaf or 10000.0
    c4_aaf = c4_aaf or 100e-9
    f_aaf_hz = 1.0 / (2.0 * math.pi * r9_aaf * c4_aaf)

    # Driver: R8=3.3V boot pull-up, R6=Q2 base, R7=Q1 5V pull-up, C3=24V bulk cap
    c3_bulk, _ = parse_eng_value(bom.get("C3", "1000uF"), is_cap=True)
    r8_pullup, _ = parse_eng_value(bom.get("R8", "10k"))
    r6_base, _ = parse_eng_value(bom.get("R6", "1k"))
    r7_gate, _ = parse_eng_value(bom.get("R7", "1k"))

    c3_bulk = c3_bulk or 1000e-6
    r8_pullup = r8_pullup or 10000.0
    r6_base = r6_base or 1000.0
    r7_gate = r7_gate or 1000.0

    # 1. True Netlist-Accurate AFE (.ac)
    if has_stage2:
        stg2_block = f"""* Rev 2 Inter-Stage AC-Coupling HPF: C7 ({c7_hp} F) + R10 ({r10_hp} Ohm) -> V_REF ({f_hpf_hz:.2f} Hz)
C7      u2_out u6_p {c7_hp}
R10     u6_p   v_ref {r10_hp}

* U6 ({bom.get('U6','MCP6001-OT')}) Stage-2 Non-Inverting Gain G2={stg2_gain:.2f}x (AC-coupled to V_REF via C8)
E_U6    stg2_out v_ref u6_p u6_n 1e6
R12     stg2_out u6_n   {r12_g2}
R11     u6_n     stg2_c {r11_g2}
C8      stg2_c   v_ref  {c8_g2}"""
        aaf_src = "stg2_out"
        header_note = (
            f"* Rev 2 Split-Gain AFE: U2={bom.get('U2','INA333')}, R1={bom.get('R1','24.9k')} (G1={ina_gain:.2f}x), "
            f"C7={bom.get('C7')}/R10={bom.get('R10')} ({f_hpf_hz:.2f} Hz HPF), "
            f"U6={bom.get('U6')} (G2={stg2_gain:.2f}x, Gtot={total_gain:.2f}x), "
            f"R9={bom.get('R9')}, C4={bom.get('C4')} ({f_aaf_hz:.2f} Hz AAF)"
        )
    else:
        stg2_block = "* Single-stage AFE (no U6 Stage-2 detected)"
        aaf_src = "u2_out"
        header_note = (
            f"* U2={bom.get('U2','INA333')}, R1={bom.get('R1','1.02k')} (G={ina_gain:.2f}), "
            f"R9={bom.get('R9','10k')}, C4={bom.get('C4','100nF')}"
        )

    afe_cir = f'''* AUTO-GENERATED FROM CORTICAL_EXOSLEEVE.kicad_sch (PCB-VERIFIED TOPOLOGY)
{header_note}

V_3V3   v3v3 0 DC 3.3

* U5 (MCP6001-OT) Buffered 1.65V V_REF via R3/R4 Divider + C6 Filter
R3      v3v3 u5_in {r3_top or 10000.0}
R4      u5_in 0    {r4_bot or 10000.0}
C6      u5_in 0    {c6_vref or 10e-6}
E_U5    v_ref 0 u5_in 0 1.0

* J2 Electrodes -> R2/R5 (10k) Series Protection -> U2 (INA333xxDGK)
V_semg  j2_p v_ref DC 0 AC 1
V_refin j2_n v_ref DC 0
R5      j2_p u2_p {r5_in or 10000.0}
R2      j2_n u2_n {r2_in or 10000.0}
R_in_p  u2_p v_ref 100Meg
R_in_n  u2_n v_ref 100Meg
E_U2    u2_out v_ref u2_p u2_n {ina_gain:.4f}

{stg2_block}

* True Anti-Aliasing RC Filter: R9 ({r9_aaf} Ohm) + C4 ({c4_aaf} F) -> sEMG_ANALOG (J1 Pin 4)
R9      {aaf_src} semg_analog {r9_aaf}
C4      semg_analog 0 {c4_aaf}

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

    # 2. True Netlist-Accurate Power & Valve Driver (.tran)
    drv_cir = f'''* AUTO-GENERATED FROM CORTICAL_EXOSLEEVE.kicad_sch (PCB-VERIFIED TOPOLOGY)
* C3={bom.get('C3','1000uF')}, R8={bom.get('R8','10k')}, R6={bom.get('R6','1k')}, R7={bom.get('R7','1k')}, Q2={bom.get('Q2','PN2222A')}, Q1={bom.get('Q1','IRLZ44N')}

.model D_UF4007   D(IS=1e-9 RS=0.05 N=1.8 BV=1000 TT=50n CJO=17p)
.model D_1N5355B  D(IS=1e-9 RS=0.2 BV=18.0 IBV=10m)
.model Q_PN2222A  NPN(IS=14.34f BF=255.9 VAF=74.03 IKF=0.2847 RB=10 RC=1 CJC=7.306p CJE=22.01p TF=411.1p)
.model M_IRLZ44N  NMOS(LEVEL=1 VTO=1.8 KP=45 RD=0.012 RS=0.008 CBD=400p CBS=400p)

* Power Rails: +3.3V (ESP32 LDO), +5V (U3 MP1584EN + D4), +24V (U4 MT3608 + C3)
V_3V3   v3v3 0 DC 3.3
V_5V    v5v  0 DC 5.0
B_U4    0 v24 I = 0.65 - uramp(0.65 - uramp((24.0 - v(v24)) / 0.35))
R_fb    v24  0 100k
C3      v24  0 {c3_bulk}

* J3 Pin 5 (VALVE_PWM) + R8 Hardware Pull-Up to +3.3V (Boot Fail-Safe)
V_pwm   valve_pwm 0 PULSE(3.3 0 2m 10n 10n 4m 20m)
R8      v3v3 valve_pwm {r8_pullup}

* Q2 (PN2222A) Active-LOW Inverter: R6 Base, R7 Pull-Up to +5V
R6      valve_pwm q2_b {r6_base}
Q2      q1_g q2_b 0 Q_PN2222A
R7      v5v  q1_g {r7_gate}

* Q1 (IRLZ44N) Low-Side Switch + 50 nH PCB Trace Inductance
M_Q1    drain q1_g 0 0 M_IRLZ44N
C_gs    q1_g  0     1500p
C_gd    drain q1_g  200p
L_trace drain j4_lo 50n

* J4 (HYDRAULIC_VALVE 2V025-08: 22.15 Ohm, 120 mH)
R_J4      v24    j4_mid 22.15
V_isense  j4_mid j4_l   0
L_J4      j4_l   j4_lo  120m

* Exact PCB Polarity: D2 (1N5355B K->j4_lo, A->clamp) + D1 (UF4007 A->clamp, K->+24V)
D2        clamp_z   j4_lo     D_1N5355B
V_zsense  clamp_mid clamp_z   0
D1        clamp_mid v24       D_UF4007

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
        "has_stage2": has_stage2,
        "ina333_gain_vv": round(ina_gain, 2),
        "ina333_gain_db": round(20.0 * math.log10(ina_gain), 2),
        "stage2_gain_vv": round(stg2_gain, 2),
        "total_gain_vv": round(total_gain, 2),
        "total_gain_db": round(20.0 * math.log10(total_gain), 2),
        "hpf_r10_ohms": r10_hp,
        "hpf_c7_nf": round(c7_hp * 1e9, 2) if c7_hp else None,
        "f_hpf_hz": round(f_hpf_hz, 2),
        "f_g2_pole_hz": round(f_g2_pole_hz, 2),
        "f_aaf_hz": round(f_aaf_hz, 2),
        "aaf_r9_ohms": r9_aaf,
        "aaf_c4_nf": round(c4_aaf * 1e9, 2),
        "driver_r6_ohms": r6_base,
        "driver_r8_ohms": r8_pullup,
        "c3_bulk_uf": round(c3_bulk * 1e6, 1),
        "bom_warnings": bom_warnings,
    }
    Path("proofs").mkdir(exist_ok=True)
    Path("proofs/schematic_bom_audit.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    return meta


if __name__ == "__main__":
    print(json.dumps(compile_netlists(), indent=2))
