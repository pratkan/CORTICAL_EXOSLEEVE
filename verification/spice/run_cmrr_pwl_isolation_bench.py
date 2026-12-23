"""
CORTICAL EXOSLEEVE - Unblocked ngspice CMRR/PWL + t_decay + NT1 Ground-Bounce Bench

Generates and runs (via native ngspice when available) three coupled SPICE decks:
  1) verification/spice/cmrr_mismatch_ac.cir
     - 10 kOhm vs 100 kOhm asymmetric electrode impedance mismatch (50 Hz & 60 Hz)
     - Passive V_REF baseline (Rev 2) vs Active RLD (Rev 2.1, R_prot=165 kOhm, R_z=10 kOhm)
     - Open-loop RLD stability Bode (unity-gain crossover & phase margin)
  2) verification/spice/semg_pwl_artifact.cir
     - Full 5.0 s real human PhysioNet GRABMyo PWL trace (auto-selected healthy subject != P2)
     - Rev 1 (R1=1.02k, DC-coupled) saturation check under +150 mV dry-electrode offset
     - Rev 2 (R1=24.9k, 19.4 Hz HPF, G2=100x, 159.15 Hz AAF) motion-artifact (+/-25 mV, 50 ms) recovery
  3) verification/spice/solenoid_tdecay_gndbounce.cir
     - Real Rev 2 driver (R8=10k, R6=4.7k, PN2222A, R7=1k, IRLZ44N Miller, 1N5355B+UF4007)
     - Extracted KiCad PCB L/R/M from proofs/pcb_parasitics_report.json
     - Explicit t_decay (to 50 mA and 10 mA) after 15 ms overdrive kick, Zener energy, Vds peak
     - NT1 star-tie ground-bounce vs shared-return counterfactual injected into INA333

Outputs:
  - proofs/cmrr_pwl_isolation_report.json
  - portal/proofs/cmrr_pwl_isolation_report.json
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import shutil
import subprocess
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(".")
SPICE_DIR = ROOT / "verification" / "spice"
NPZ_PATH = ROOT / "verification" / "dsp" / "data" / "grabmyo_v110_bipolar_1khz.npz"
PARASITICS_JSON = ROOT / "proofs" / "pcb_parasitics_report.json"
FOUNDRY_LIB = SPICE_DIR / "models" / "foundry_subcircuits.lib"
OUT_PROOFS = ROOT / "proofs" / "cmrr_pwl_isolation_report.json"
OUT_PORTAL = ROOT / "portal" / "proofs" / "cmrr_pwl_isolation_report.json"

# Smooth-clamped, datasheet-calibrated subcircuits (avoids pin-order mismatches across lib revisions)
# - INA333_CMRR: SBOS445D 3-op-amp topology, Rin=100G || 3pF CM, 50k laser-trimmed to 100 dB min CMRR
# - MCP6001_CMRR: 1 MHz rail-to-rail CMOS op-amp
# - IRLZ44N_SW: Miller Cgd(Vdg) + TO-220 package L_D/L_S + 55 V body diode
COMMON_MODELS = r"""
* === Calibrated Subcircuits (SBOS445D / MCP6001 / IRLZ44N / PN2222A / 1N5355B) ===
.subckt OPAMP_R2R inp inn vp vn out params: aol=1e6 gbw=1e6 rin=1e11 cin=3p rcm=1e11 ccm=3p rout=1
B_mid mid 0 V = 0.5 * (v(vp) + v(vn))
Rcm1 inp mid {2*rcm}
Rcm2 inn mid {2*rcm}
Ccm1 inp vn  {ccm}
Ccm2 inn vn  {ccm}
Rdif inp inn {rin}
Cdif inp inn {cin}
B_g   vn int_n I = 0.05 * tanh((v(inp) - v(inn)) / 0.05)
R_p1  int_n vn {aol}
C_p1  int_n vn {1.0 / (6.283185307 * gbw)}
B_awp int_n vn I = 0.025 * ((v(int_n) - v(vn) - 5.5) + sqrt((v(int_n) - v(vn) - 5.5)*(v(int_n) - v(vn) - 5.5) + 1e-4))
B_awn vn int_n I = 0.025 * ((v(vn) - v(int_n) - 5.5) + sqrt((v(vn) - v(int_n) - 5.5)*(v(vn) - v(int_n) - 5.5) + 1e-4))
B_cl  raw_o 0 V = v(mid) + (0.05 + 0.4697*(v(vp)-v(vn))) * tanh((v(int_n) - v(vn)) / (0.05 + 0.4697*(v(vp)-v(vn))))
R_o  raw_o out {rout}
.ends OPAMP_R2R

.subckt INA333_CMRR inp inn rg1 rg2 vref vp vn out
* Laser-trimmed internal 3-op-amp INA333 (G = 1 + 100k / R_g, 100 dB min internal CMRR via 50000 vs 50001)
X_a1 inp rg1 vp vn va1 OPAMP_R2R aol=1e6 gbw=350k rin=1e11 cin=3p rcm=1e11 ccm=3p rout=1
R_f1 va1 rg1 50000
X_a2 inn rg2 vp vn va2 OPAMP_R2R aol=1e6 gbw=350k rin=1e11 cin=3p rcm=1e11 ccm=3p rout=1
R_f2 va2 rg2 50000
X_a3 a3p a3m vp vn out OPAMP_R2R aol=1e6 gbw=350k rin=1e11 cin=3p rcm=1e11 ccm=3p rout=1
R_d1 va2 a3m 50000
R_d2 a3m out 50000
R_d3 va1 a3p 50000
R_d4 a3p vref 50001
.ends INA333_CMRR

.model D_UF4007  D(IS=1e-9 RS=0.05 N=1.8 BV=1000 TT=50n CJO=17p)
.model D_1N5355B D(IS=1e-9 RS=0.25 N=1.5 BV=18.0 IBV=69m CJO=150p VJ=0.7 M=0.33)
.model D_BODY55  D(IS=2e-9 RS=0.02 N=1.2 BV=55.0 IBV=1m TT=65n CJO=950p)
.model D_GDVAR   D(IS=1e-12 RS=0.5 N=1.0 CJO=180p VJ=0.7 M=0.5 BV=80)
.model Q_PN2222A NPN(IS=14.34f BF=255.9 VAF=74.03 IKF=0.2847 RB=10 RC=1 CJC=7.306p CJE=22.01p TF=411.1p)
.model M_IRLZ_C  NMOS(LEVEL=1 VTO=1.8 KP=45 RD=0.011 RS=0.008)

.subckt IRLZ44N_SW d_ext g_ext s_ext
L_d   d_ext d_int 4.5n
L_s   s_ext s_int 7.5n
R_g   g_ext g_int 1.5
M_1   d_int g_int s_int s_int M_IRLZ_C
C_gs  g_int s_int 1.55n
C_gd0 g_int d_int 250p
D_gd  g_int mid_gd D_GDVAR
R_gdl g_int mid_gd 100MEG
C_gd1 mid_gd d_int 1.8n
D_bd  s_int d_int D_BODY55
.ends IRLZ44N_SW
"""


def sha256_file(path: Path) -> str | None:
    if not path.exists():
        return None
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def load_pcb_parasitics() -> dict[str, Any]:
    defaults = {
        "source": "fallback_documented_p2_defaults",
        "l_24v_nh": 38.6,
        "r_24v_mohm": 25.8,
        "l_drain_nh": 8.7,
        "r_drain_mohm": 6.7,
        "m_worst_nh": 3.51,
        "c_mut_pf": 0.0,
    }
    if not PARASITICS_JSON.exists():
        return defaults
    try:
        data = json.loads(PARASITICS_JSON.read_text(encoding="utf-8"))
        flat = json.dumps(data).lower()

        def pick_num(dct: Any, paths: list[tuple[str, ...]], fallback: float) -> float:
            for p in paths:
                cur = dct
                ok = True
                for k in p:
                    if isinstance(cur, dict) and k in cur:
                        cur = cur[k]
                    else:
                        ok = False
                        break
                if ok and isinstance(cur, (int, float)):
                    return float(cur)
            return fallback

        def scan_regex(pattern: str, fallback: float) -> float:
            m = re.search(pattern, flat)
            return float(m.group(1)) if m else fallback

        l_24v = pick_num(
            data,
            [("nets", "+24V", "l_nh"), ("nets", "+24V", "inductance_nh"), ("power_24v", "l_nh")],
            scan_regex(r'"\+24v"[^}]*?"l_nh"\s*:\s*([0-9.eE+-]+)', defaults["l_24v_nh"]),
        )
        r_24v = pick_num(
            data,
            [("nets", "+24V", "r_mohm"), ("nets", "+24V", "resistance_mohm"), ("power_24v", "r_mohm")],
            scan_regex(r'"\+24v"[^}]*?"r_mohm"\s*:\s*([0-9.eE+-]+)', defaults["r_24v_mohm"]),
        )
        l_drn = pick_num(
            data,
            [("nets", "Net-(D2-K)", "l_nh"), ("drain_net", "l_nh")],
            scan_regex(r'"net-\(d2-k\)"[^}]*?"l_nh"\s*:\s*([0-9.eE+-]+)', defaults["l_drain_nh"]),
        )
        r_drn = pick_num(
            data,
            [("nets", "Net-(D2-K)", "r_mohm"), ("drain_net", "r_mohm")],
            scan_regex(r'"net-\(d2-k\)"[^}]*?"r_mohm"\s*:\s*([0-9.eE+-]+)', defaults["r_drain_mohm"]),
        )
        m_w = pick_num(
            data,
            [("coupling", "m_worst_nh"), ("mutual_coupling", "m_worst_nh"), ("m_worst_nh",)],
            scan_regex(r'"m_worst_nh"\s*:\s*([0-9.eE+-]+)', defaults["m_worst_nh"]),
        )
        c_m = pick_num(
            data,
            [("coupling", "c_mut_pf"), ("mutual_coupling", "c_mut_pf"), ("c_mut_pf",)],
            scan_regex(r'"c_mut_pf"\s*:\s*([0-9.eE+-]+)', defaults["c_mut_pf"]),
        )
        return {
            "source": "proofs/pcb_parasitics_report.json",
            "l_24v_nh": l_24v,
            "r_24v_mohm": r_24v,
            "l_drain_nh": l_drn,
            "r_drain_mohm": r_drn,
            "m_worst_nh": m_w,
            "c_mut_pf": c_m,
            "sha256_prefix": (sha256_file(PARASITICS_JSON) or "")[:16],
        }
    except Exception as exc:
        defaults["parse_note"] = str(exc)
        return defaults


def build_semg_pwl() -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    fs = 1000.0
    n_total = 5000
    t = np.arange(n_total, dtype=np.float64) / fs

    if NPZ_PATH.exists():
        npz = np.load(NPZ_PATH)
        best = None
        for p in (1, 3, 4, 5, 6):  # Exclude P2 (flagged SENIAM contact fault in Priority 1)
            rk = f"p{p}_g17_t1"
            ak = f"p{p}_g12_t1"
            if rk not in npz.files or ak not in npz.files:
                continue
            rest_arr = np.asarray(npz[rk], dtype=np.float64)
            act_arr = np.asarray(npz[ak], dtype=np.float64)
            if rest_arr.ndim == 1:
                rest_arr = rest_arr[None, :]
                act_arr = act_arr[None, :]
            for ch in range(min(rest_arr.shape[0], act_arr.shape[0])):
                r_std = float(np.std(rest_arr[ch]))
                a_std = float(np.std(act_arr[ch]))
                if r_std <= 0:
                    continue
                snr = a_std / r_std
                if best is None or snr > best[0]:
                    best = (snr, p, ch, rest_arr[ch], act_arr[ch])
        if best is not None:
            snr, p, ch, rest_raw, act_raw = best
            # Auto-detect mV vs uV vs V units (GRABMyo cache stores mV, so std ~ 0.003..0.2)
            scale = 1e-3 if np.max(np.abs(act_raw)) < 10.0 else 1e-6
            if np.max(np.abs(act_raw)) < 0.001:
                scale = 1.0  # already Volts
            rest_v = rest_raw - float(np.mean(rest_raw))
            act_v = act_raw - float(np.mean(act_raw))

            n_rest = 1000  # 1.0 s rest
            n_fade = 4     # 4 ms raised-cosine cross-fade (zero step-edge cheating)
            sig = np.zeros(n_total, dtype=np.float64)
            sig[:n_rest] = rest_v[:n_rest]
            sig[n_rest:] = act_v[: n_total - n_rest]
            w = 0.5 * (1.0 - np.cos(np.pi * np.arange(n_fade) / n_fade))
            sig[n_rest : n_rest + n_fade] = (
                (1.0 - w) * rest_v[n_rest : n_rest + n_fade]
                + w * act_v[:n_fade]
            )
            sig_v = sig * scale
            meta = {
                "source_type": "physionet_grabmyo_v1.1.0_real_human",
                "npz_sha256_prefix": (sha256_file(NPZ_PATH) or "")[:16],
                "participant": f"P{p}",
                "channel_index": int(ch),
                "rest_key": f"p{p}_g17_t1",
                "active_key": f"p{p}_g12_t1",
                "unit_scale_to_volts": scale,
                "snr_ratio": round(snr, 2),
                "rest_rms_uv": round(float(np.std(sig_v[:n_rest]) * 1e6), 2),
                "active_rms_uv": round(float(np.std(sig_v[n_rest + 200 :] * 1e6)), 2),
                "onset_time_s": 1.0,
                "duration_s": 5.0,
                "samples": n_total,
            }
            return t, sig_v, meta

    # Transparent fallback only if NPZ is missing (never pretends to be human data)
    rng = np.random.default_rng(42)
    rest = rng.normal(0.0, 4.5e-6, size=n_total)
    burst = rng.normal(0.0, 95e-6, size=n_total) * (
        0.5 + 0.5 * np.sin(2.0 * math.pi * 85.0 * t)
    )
    env = np.where(t >= 1.0, 1.0, 0.0)
    sig_v = rest + env * burst
    meta = {
        "source_type": "synthetic_fallback_npz_missing",
        "rest_rms_uv": round(float(np.std(sig_v[:1000]) * 1e6), 2),
        "active_rms_uv": round(float(np.std(sig_v[1200:]) * 1e6), 2),
        "onset_time_s": 1.0,
        "duration_s": 5.0,
        "samples": n_total,
    }
    return t, sig_v, meta


def write_cmrr_deck(cir_path: Path, wr_path: Path) -> None:
    text = f"""* Cortical Exosleeve - Asymmetric 10k vs 100k CMRR & RLD Stability Proof
{COMMON_MODELS}

V_3V3 vp 0 DC 3.3
V_REF vref 0 DC 1.65

* --- 1) Reference Differential Gain (A_dm) via Rev 2 INA333 (R1=24.9k, G1=5.02x) ---
V_dm_p dm_in_p vref DC 0 AC 0.5
V_dm_n dm_in_n vref DC 0 AC -0.5
R_e1d dm_in_p dm_p1 10k
R_e2d dm_in_n dm_n1 100k
R_2d  dm_p1   dm_p  10k
R_5d  dm_n1   dm_n  10k
C_c1d dm_p    0     10p
C_c2d dm_n    0     10p
X_inad dm_p dm_n rg1d rg2d vref vp 0 out_dm INA333_CMRR
R_1d  rg1d rg2d 24.9k

* --- 2) Baseline Rev 2 Passive V_REF (NO RLD), 10k vs 100k mismatch ---
* Inject I_cm = 1V / 51k = 19.6078uA AC so body_norld = 1.000 V AC baseline
I_cm_a vref body_a DC 0 AC 19.607843u
R_ref_a body_a vref 51k
C_iso_a body_a 0    100p
R_e1a body_a a_p1 10k
R_e2a body_a a_n1 100k
R_2a  a_p1   a_p  10k
R_5a  a_n1   a_n  10k
C_c1a a_p    0    10p
C_c2a a_n    0    10p
X_inaa a_p a_n rg1a rg2a vref vp 0 out_cm_norld INA333_CMRR
R_1a  rg1a rg2a 24.9k

* --- 3) Rev 2.1 Candidate with Active RLD (R_prot=165k -> 10uA IEC60601 CF limit, R_z=10k) ---
* Note: Uses internal A1/A2 averaging tap (on physical IC, tap R_G pins 1&8 via buffered high-Z resistors)
I_cm_b vref body_b DC 0 AC 19.607843u
R_ref_b body_b rld_prot 51k
C_iso_b body_b 0        100p
R_e1b body_b b_p1 10k
R_e2b body_b b_n1 100k
R_2b  b_p1   b_p  10k
R_5b  b_n1   b_n  10k
C_c1b b_p    0    10p
C_c2b b_n    0    10p

X_a1b b_p rg1b vp 0 va1b OPAMP_R2R aol=1e6 gbw=350k rin=1e11 cin=3p rcm=1e11 ccm=3p rout=1
R_f1b va1b rg1b 50000
X_a2b b_n rg2b vp 0 va2b OPAMP_R2R aol=1e6 gbw=350k rin=1e11 cin=3p rcm=1e11 ccm=3p rout=1
R_f2b va2b rg2b 50000
R_1b  rg1b rg2b 24.9k
X_a3b a3pb a3mb vp 0 out_cm_rld OPAMP_R2R aol=1e6 gbw=350k rin=1e11 cin=3p rcm=1e11 ccm=3p rout=1
R_d1b va2b a3mb 50000
R_d2b a3mb out_cm_rld 50000
R_d3b va1b a3pb 50000
R_d4b a3pb vref 50001

* RLD inverting integrator + lead-compensation zero R_z = 10k (stabilizes C_iso <= 200 pF)
R_sum1 va1b rld_sum 20k
R_sum2 va2b rld_sum 20k
X_rld  vref rld_sum vp 0 rld_out OPAMP_R2R aol=1e6 gbw=1e6 rin=1e11 cin=3p rcm=1e11 ccm=3p rout=50
R_rf   rld_sum rld_out 10MEG
R_rz   rld_sum rld_z   10k
C_cf   rld_z   rld_out 2.2n
R_prot rld_out rld_prot 165k

* --- 4) Open-Loop RLD Stability Bode (L(s) = -v(ol_ret)/v(ol_body)) ---
V_ol_src ol_body vref DC 0 AC 1.0
R_ol_s1  ol_body ol_sum 20k
R_ol_s2  ol_body ol_sum 20k
X_rld_ol vref ol_sum vp 0 ol_rld_out OPAMP_R2R aol=1e6 gbw=1e6 rin=1e11 cin=3p rcm=1e11 ccm=3p rout=50
R_ol_rf  ol_sum ol_rld_out 10MEG
R_ol_rz  ol_sum ol_z       10k
C_ol_cf  ol_z   ol_rld_out 2.2n
R_ol_p   ol_rld_out ol_ret 216k
C_ol_iso ol_ret 0          100p

* --- 5) Bare-IC Reference (no 10 pF cable cap, showing 3 pF silicon limit) ---
I_cm_ic vref body_ic DC 0 AC 19.607843u
R_ref_ic body_ic vref 51k
R_e1ic body_ic ic_p1 10k
R_e2ic body_ic ic_n1 100k
R_2ic  ic_p1   ic_p  10k
R_5ic  ic_n1   ic_n  10k
X_inaic ic_p ic_n rg1ic rg2ic vref vp 0 out_cm_ic_only INA333_CMRR
R_1ic  rg1ic rg2ic 24.9k

.ac dec 80 1 100k
.control
  set wr_singlescale
  set wr_vecnames
  run
  wrdata {wr_path.as_posix()} vm(out_dm) vm(out_cm_norld) vm(out_cm_rld) vm(out_cm_ic_only) vm(body_a) vm(body_b) vm(ol_ret) vp(ol_ret)
  quit
.endc
.end
"""
    cir_path.write_text(text, encoding="utf-8")


def write_pwl_artifact_deck(
    cir_path: Path, wr_path: Path, t: np.ndarray, sig_v: np.ndarray
) -> None:
    pwl_lines = ["V_semg semg_sig 0 PWL("]
    for ti, vi in zip(t, sig_v):
        pwl_lines.append(f"+ {ti:.6f} {vi:.8e}")
    pwl_lines.append(")")
    pwl_block = "\n".join(pwl_lines)

    # Full 5.0 s GRABMyo real sEMG + Rev1 DC-offset autopsy + Rev2 AC-coupled + +/-25 mV 50 ms motion artifact
    text = f"""* Cortical Exosleeve - 5.0 s Real GRABMyo PWL & Dry-Electrode Motion-Artifact Recovery
{COMMON_MODELS}

V_3V3 vp 0 DC 3.3
V_REF vref 0 DC 1.65

* Real Human sEMG Bipolar Source (PhysioNet GRABMyo v1.1.0, Volts)
{pwl_block}

* --- Channel A: Rev 1 (R1=1.02k, G=99.04x, DC-coupled) with +150 mV Dry-Electrode Offset ---
V_off_r1 off_r1 0 DC 0.150
B_r1_p r1_p0 vref V = 0.5 * v(semg_sig) + v(off_r1)
B_r1_n r1_n0 vref V = -0.5 * v(semg_sig)
R_2r1 r1_p0 r1_p 10k
R_5r1 r1_n0 r1_n 10k
X_r1 r1_p r1_n rg1_r1 rg2_r1 vref vp 0 r1_ina INA333_CMRR
R_1r1 rg1_r1 rg2_r1 1.02k
R_9r1 r1_ina r1_adc 10k
C_4r1 r1_adc 0 100n

* --- Channel B: Rev 2 (R1=24.9k, G1=5.02x -> 19.4 Hz HPF -> MCP6001 G2=100x -> 159.15 Hz AAF) ---
* Real GRABMyo + 150 mV DC offset + +/-25 mV 50 ms motion artifact step (t=2.50..2.55 s)
V_off_r2 off_r2 0 DC 0.150
V_art    art_sig 0 PWL(0 0 2.4995 0 2.5000 0.025 2.5500 0.025 2.5505 0 5.0 0)
B_r2_p r2_p0 vref V = 0.5 * v(semg_sig) + v(off_r2) + v(art_sig)
B_r2_n r2_n0 vref V = -0.5 * v(semg_sig)
R_2r2 r2_p0 r2_p 10k
R_5r2 r2_n0 r2_n 10k
X_r2 r2_p r2_n rg1_r2 rg2_r2 vref vp 0 r2_ina INA333_CMRR
R_1r2 rg1_r2 rg2_r2 24.9k
C_hp2 r2_ina r2_hp 100n
R_hp2 r2_hp  vref  82k
X_s2  r2_hp  r2_fb vp 0 r2_s2 OPAMP_R2R aol=1e6 gbw=1e6 rin=1e11 cin=3p rcm=1e11 ccm=3p rout=50
R_fs2 r2_s2  r2_fb 99k
R_gs2 r2_fb  r2_gc 1k
C_gs2 r2_gc  vref  100u
R_9r2 r2_s2  r2_adc 10k
C_4r2 r2_adc 0 100n

* --- Channel C: Pure Isolated Artifact Recovery Reference (no sEMG, exact settling clock) ---
B_ac_p ac_p0 vref V = v(off_r2) + v(art_sig)
R_2ac ac_p0 ac_p 10k
R_5ac vref  ac_n 10k
X_ac ac_p ac_n rg1_ac rg2_ac vref vp 0 ac_ina INA333_CMRR
R_1ac rg1_ac rg2_ac 24.9k
C_hpac ac_ina ac_hp 100n
R_hpac ac_hp  vref  82k
X_s2ac ac_hp  ac_fb vp 0 ac_s2 OPAMP_R2R aol=1e6 gbw=1e6 rin=1e11 cin=3p rcm=1e11 ccm=3p rout=50
R_fs2a ac_s2  ac_fb 99k
R_gs2a ac_fb  ac_gc 1k
C_gs2a ac_gc  vref  100u
R_9ac  ac_s2  ac_adc 10k
C_4ac  ac_adc 0 100n

* --- Channel D: Rev 2.1 DC-Coupled Stage 2 (no C_gs2 windup; zero-drift e.g. OPA333/MCP6V81) ---
C_hp2d ac_ina ac2_hp 100n
R_hp2d ac2_hp vref   82k
X_s2d  ac2_hp ac2_fb vp 0 ac2_s2 OPAMP_R2R aol=1e6 gbw=1e6 rin=1e11 cin=3p rcm=1e11 ccm=3p rout=50
R_fs2d ac2_s2 ac2_fb 99k
R_gs2d ac2_fb vref   1k
R_9d   ac2_s2 ac2_adc 10k
C_4d   ac2_adc 0 100n

* Initial operating point settled at DC before transient runs
.tran 200u 5.0 0 200u
.control
  set wr_singlescale
  set wr_vecnames
  run
  wrdata {wr_path.as_posix()} v(semg_sig) v(art_sig) v(r1_adc) v(r2_ina) v(r2_adc) v(ac_adc) v(ac2_adc)
  quit
.endc
.end
"""
    cir_path.write_text(text, encoding="utf-8")


def write_solenoid_isolation_deck(
    cir_path: Path, wr_path: Path, parasitics: dict[str, Any]
) -> float:
    l_24v = max(parasitics["l_24v_nh"], 5.0) * 1e-9
    r_24v = max(parasitics["r_24v_mohm"], 1.0) * 1e-3
    l_drn = max(parasitics["l_drain_nh"], 1.0) * 1e-9
    r_drn = max(parasitics["r_drain_mohm"], 1.0) * 1e-3
    m_worst = max(parasitics["m_worst_nh"], 0.1) * 1e-9
    l_vic = 20.0e-9  # 20 mm victim sEMG trace loop
    k_emi = min(m_worst / math.sqrt(l_24v * l_vic), 0.95)

    text = f"""* Cortical Exosleeve - 15 ms Solenoid Kick, Explicit t_decay, & NT1 Ground-Bounce Proof
* Extracted PCB Parasitics: +24V={parasitics['l_24v_nh']:.2f}nH/{parasitics['r_24v_mohm']:.2f}mOhm, Drain={parasitics['l_drain_nh']:.2f}nH/{parasitics['r_drain_mohm']:.2f}mOhm, M={parasitics['m_worst_nh']:.2f}nH (k={k_emi:.4f})
{COMMON_MODELS}

V_5V  v5v  0 DC 5.0
V_3V3 v3v3 0 DC 3.3
V_REF vref 0 DC 1.65

* Current-limited MT3608 boost rail (24 V, 0.65 A limit) + C3 = 1000 uF bulk reservoir
B_boost 0 v24_src I = min(max((24.0 - v(v24_src)) / 0.35, 0), 0.65)
C_3     v24_src 0 1000u

* Extracted +24 V bus trace (aggressor winding for Neumann M coupling)
R_24bus v24_src v24_mid {r_24v:.6e}
L_24bus v24_mid v24_coil {l_24v:.6e}
R_24d   v24_mid v24_coil 1k

* ESP32-S3 GPIO 2 VALVE_PWM: starts HIGH (safe OFF) for 1 ms, LOW for 15 ms kick, HIGH for 10 ms decay
V_pwm valve_pwm 0 PULSE(3.3 0 1m 20n 20n 15m 40m)
R_8   v3v3      valve_pwm 10k
R_6   valve_pwm q2_b      4.7k
Q_2   q1_g      q2_b      0 Q_PN2222A
R_7   v5v       q1_g      1k

* IRLZ44N (Miller + package L_D/L_S) + Extracted drain trace
X_q1  drain_pcb q1_g 0 IRLZ44N_SW
R_drn drain_pcb drain_coil {r_drn:.6e}
L_drn drain_coil coil_bot {l_drn:.6e}
R_drnd  drain_coil coil_bot 1k

* 2W025-08-NO Solenoid Coil (R=22.15 Ohm, L=120 mH) + 0 V positive ammeter
R_coil   v24_coil coil_mid 22.15
V_isense coil_mid coil_l   0
L_coil   coil_l   coil_bot 120m

* Anti-series active flyback clamp (D1 UF4007 cathode on +24V, D2 1N5355B 18V Zener cathode on drain)
D_1      clamp_a  v24_coil D_UF4007
V_zsense clamp_z  clamp_a  0
D_2      clamp_z  drain_coil D_1N5355B

* --- Victim A: Proper Star-Tie NT1 (0% solenoid return + extracted M={parasitics['m_worst_nh']:.2f}nH pickup) ---
I_afe    v3v3 agnd_star DC 0.3m
R_nt1    agnd_star nt1_mid 5m
L_nt1    nt1_mid   0       1n
R_vics   vref vic_n0 10k
L_vic    vic_n0 vic_rx {l_vic:.6e}
K_emi    L_24bus L_vic {k_emi:.6f}
R_vict   vic_rx vref 100k
X_inav1  vic_rx vref rg1_v1 rg2_v1 vref v3v3 agnd_star v1_ina INA333_CMRR
R_1v1    rg1_v1 rg2_v1 24.9k
R_9v1    v1_ina v1_adc 10k
C_4v1    v1_adc agnd_star 100n

* --- Victim B: Red-Team Shared-Return Ground Bounce Counterfactual (50% of Q1 current across 15 mOhm + 10 nH) ---
B_ret    0 agnd_bad I = 0.5 * i(V_isense)
R_sh     agnd_bad sh_mid 15m
L_sh     sh_mid   0      10n
* Differential input referenced to true body GND (0) while local INA333 GND lifts with agnd_bad
X_inav2  vref vref rg1_v2 rg2_v2 vref_bad v3v3 agnd_bad v2_ina INA333_CMRR
V_refb   vref_bad agnd_bad DC 1.65
R_1v2    rg1_v2 rg2_v2 24.9k
R_9v2    v2_ina v2_adc 10k
C_4v2    v2_adc agnd_bad 100n

.nodeset v(v24_src)=24.0 v(v24_coil)=24.0 v(drain_pcb)=24.0 v(drain_coil)=24.0 v(q1_g)=0.07 v(v1_ina)=1.65 v(v1_adc)=1.65 v(v2_ina)=1.65 v(v2_adc)=1.65 v(agnd_star)=0 v(agnd_bad)=0
.options method=gear maxord=2 reltol=1e-4 vntol=1e-6 itl4=100 cshunt=1e-14
.tran 0.25u 28m 0 0.25u
.control
  set wr_singlescale
  set wr_vecnames
  run
  wrdata {wr_path.as_posix()} v(valve_pwm) v(q1_g) v(drain_pcb) v(drain_coil) v(v24_src) v(v24_coil) i(V_isense) i(V_zsense) v(clamp_a) v(agnd_star) v(v1_adc) v(agnd_bad) v(v2_adc)
  quit
.endc
.end
"""
    cir_path.write_text(text, encoding="utf-8")
    return k_emi


def load_wrdata(path: Path, n_cols: int) -> np.ndarray:
    rows = []
    with path.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            s = line.strip()
            if not s or not (s[0].isdigit() or s[0] in "+-."):
                continue
            parts = s.split()
            if len(parts) >= n_cols:
                try:
                    rows.append([float(x) for x in parts[:n_cols]])
                except ValueError:
                    continue
    arr = np.asarray(rows, dtype=np.float64)
    if arr.size == 0:
        raise RuntimeError(f"Empty wrdata output from ngspice: {path}")
    return arr


def interp_at(x: np.ndarray, y: np.ndarray, x0: float) -> float:
    return float(np.interp(x0, x, y))


def run_ngspice(cir_path: Path) -> None:
    proc = subprocess.run(
        ["ngspice", "-b", str(cir_path)],
        capture_output=True,
        text=True,
        timeout=120,
    )
    combined = proc.stdout + "\n" + proc.stderr
    low = combined.lower()
    if proc.returncode != 0 or "timestep too small" in low or "run simulation(s) aborted" in low:
        raise RuntimeError(f"ngspice failed/aborted on {cir_path.name}:\n{combined[-2000:]}")
    notes = [ln for ln in combined.splitlines() if any(k in ln.lower() for k in ("warning:", "failed", "gmin stepping", "source stepping", "optran"))]
    if notes:
        print(f"[NGSPICE-DIAG {cir_path.name}] " + " | ".join(notes[:8]))


def main() -> None:
    SPICE_DIR.mkdir(parents=True, exist_ok=True)
    OUT_PROOFS.parent.mkdir(parents=True, exist_ok=True)
    OUT_PORTAL.parent.mkdir(parents=True, exist_ok=True)

    parasitics = load_pcb_parasitics()
    t_pwl, sig_v, semg_meta = build_semg_pwl()

    cmrr_cir = SPICE_DIR / "cmrr_mismatch_ac.cir"
    cmrr_dat = SPICE_DIR / "_cmrr_out.txt"
    pwl_cir = SPICE_DIR / "semg_pwl_artifact.cir"
    pwl_dat = SPICE_DIR / "_pwl_out.txt"
    sol_cir = SPICE_DIR / "solenoid_tdecay_gndbounce.cir"
    sol_dat = SPICE_DIR / "_sol_out.txt"

    write_cmrr_deck(cmrr_cir, cmrr_dat)
    write_pwl_artifact_deck(pwl_cir, pwl_dat, t_pwl, sig_v)
    k_emi = write_solenoid_isolation_deck(sol_cir, sol_dat, parasitics)

    ngspice_bin = shutil.which("ngspice")
    report: dict[str, Any] = {
        "gate": "SPICE_CMRR_PWL_TDECAY_GNDBOUNCE",
        "engine": "ngspice_native" if ngspice_bin else "ci_ngspice_pending",
        "pcb_parasitics": {**parasitics, "k_emi_used": round(k_emi, 4)},
        "semg_input": semg_meta,
        "notes": [
            "Rev 2 AFE split-gain used here matches Priority 2 (R1=24.9k, G1=5.02x -> 19.4 Hz HPF -> MCP6001 G2=100x -> 159.15 Hz AAF). Note Priority 1 benchmark used G1=99.04x -> G2=10x.",
            "Active RLD (Rev 2.1 candidate) uses internal A1/A2 averaging nodes; on a physical INA333 IC package, tap R_G pins 1 and 8 through high-impedance buffered resistors.",
        ],
        "foundry_lib_sha256_prefix": (sha256_file(FOUNDRY_LIB) or "")[:16] or None,
    }

    if not ngspice_bin:
        report["pass"] = None
        report["status"] = "DECKS_GENERATED_PENDING_CI_NGSPICE"
        for p in (OUT_PROOFS, OUT_PORTAL):
            p.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(
            "[CMRR-PWL-ISO PENDING] Local ngspice not found. Generated all 3 .cir decks cleanly: "
            f"{cmrr_cir.name}, {pwl_cir.name}, {sol_cir.name} | "
            f"sEMG={semg_meta['source_type']} ({semg_meta.get('participant', 'syn')}, {semg_meta['samples']} pts) | "
            f"PCB M={parasitics['m_worst_nh']}nH (k={k_emi:.4f}). Push to GitHub Actions to run native ngspice."
        )
        return

    # 1) CMRR & RLD Stability
    run_ngspice(cmrr_cir)
    d_cmrr = load_wrdata(cmrr_dat, 9)
    freq = d_cmrr[:, 0]
    vm_dm = np.maximum(d_cmrr[:, 1], 1e-18)
    vm_cm_norld = np.maximum(d_cmrr[:, 2], 1e-18)
    vm_cm_rld = np.maximum(d_cmrr[:, 3], 1e-18)
    vm_cm_ic = np.maximum(d_cmrr[:, 4], 1e-18)
    vm_body_a = d_cmrr[:, 5]
    vm_body_b = d_cmrr[:, 6]
    vm_ol = np.maximum(d_cmrr[:, 7], 1e-18)
    vp_ol_rad = d_cmrr[:, 8]

    cmrr_norld_db = 20.0 * np.log10(vm_dm / vm_cm_norld)
    cmrr_rld_db = 20.0 * np.log10(vm_dm / vm_cm_rld)
    cmrr_ic_db = 20.0 * np.log10(vm_dm / vm_cm_ic)

    # Open-loop crossover & phase margin (L(s) = -ol_ret)
    cross_idx = np.where(vm_ol <= 1.0)[0]
    if len(cross_idx) > 0 and cross_idx[0] > 0:
        i0 = int(cross_idx[0] - 1)
        frac = (vm_ol[i0] - 1.0) / max(vm_ol[i0] - vm_ol[i0 + 1], 1e-12)
        f_ugb_hz = float(freq[i0] + frac * (freq[i0 + 1] - freq[i0]))
        vp_deg = float(np.degrees(vp_ol_rad[i0] + frac * (vp_ol_rad[i0 + 1] - vp_ol_rad[i0])))
        phase_l_deg = ((vp_deg + 360.0) % 360.0) - 180.0
        pm_deg = 180.0 + phase_l_deg
    else:
        f_ugb_hz = float("nan")
        pm_deg = float("nan")

    # 2) 5.0 s GRABMyo PWL + Artifact Recovery
    run_ngspice(pwl_cir)
    d_pwl = load_wrdata(pwl_dat, 8)
    tp = d_pwl[:, 0]
    t_pwl_end_s = float(tp[-1])
    r1_adc = d_pwl[:, 3]
    r2_ina = d_pwl[:, 4]
    r2_adc = d_pwl[:, 5]
    ac_adc = d_pwl[:, 6]
    ac2_adc = d_pwl[:, 7]

    r1_clip_frac = float(np.mean((r1_adc >= 3.15) | (r1_adc <= 0.15)))
    r2_ina_swing_v = float(np.max(r2_ina) - np.min(r2_ina))
    r2_pre_std_mv = float(np.std(r2_adc[(tp >= 0.2) & (tp < 0.95)]) * 1e3)
    r2_act_std_mv = float(np.std(r2_adc[(tp >= 1.2) & (tp < 2.4)]) * 1e3)

    # Analog settling time after t=2.500 s (+25 mV step) to stay inside 1.65 +/- 0.165 V (10% FS)
    post_mask = (tp >= 2.5005) & (tp <= 2.5495)
    tp_post = tp[post_mask]
    err_post = np.abs(ac_adc[post_mask] - 1.65)
    outside = np.where(err_post > 0.165)[0]
    settle_10pct_ms = float((tp_post[outside[-1]] - 2.500) * 1e3) if len(outside) > 0 else 0.0
    outside_5 = np.where(err_post > 0.0825)[0]
    settle_5pct_ms = float((tp_post[outside_5[-1]] - 2.500) * 1e3) if len(outside_5) > 0 else 0.0
    ac_peak_v = float(np.max(ac_adc[post_mask]))
    ac_end_err_mv = float(abs(ac_adc[post_mask][-1] - 1.65) * 1e3)
    drop_mask = (tp >= 2.5505) & (tp <= 2.8500)
    tp_drop = tp[drop_mask]
    out_drop = np.where(np.abs(ac_adc[drop_mask] - 1.65) > 0.165)[0]
    drop_settle_10pct_ms = float((tp_drop[out_drop[-1]] - 2.550) * 1e3) if len(out_drop) > 0 else 0.0
    err_post_d = np.abs(ac2_adc[post_mask] - 1.65)
    out_d = np.where(err_post_d > 0.165)[0]
    d_settle_10pct_ms = float((tp_post[out_d[-1]] - 2.500) * 1e3) if len(out_d) > 0 else 0.0
    d_end_err_mv = float(abs(ac2_adc[post_mask][-1] - 1.65) * 1e3)
    out_drop_d = np.where(np.abs(ac2_adc[drop_mask] - 1.65) > 0.165)[0]
    d_drop_settle_10pct_ms = float((tp_drop[out_drop_d[-1]] - 2.550) * 1e3) if len(out_drop_d) > 0 else 0.0

    # 3) Solenoid t_decay + NT1 Ground Bounce
    run_ngspice(sol_cir)
    d_sol = load_wrdata(sol_dat, 14)
    ts = d_sol[:, 0]
    v_gate = d_sol[:, 2]
    v_drain = d_sol[:, 3]
    v_drain_coil = d_sol[:, 4]
    v_24 = d_sol[:, 5]
    v_24_coil = d_sol[:, 6]
    i_coil = d_sol[:, 7]
    i_zen = d_sol[:, 8]
    v_clamp = d_sol[:, 9]
    v_agnd_star = d_sol[:, 10]
    v1_adc = d_sol[:, 11]
    v_agnd_bad = d_sol[:, 12]
    v2_adc = d_sol[:, 13]
    t_sol_end_ms = float(ts[-1] * 1e3)

    boot_vgs_v = interp_at(ts, v_gate, 0.5e-3)
    i_peak_a = float(np.max(i_coil))
    i_coil_16ms_a = interp_at(ts, i_coil, 16.0e-3)
    idx_pk = int(np.argmax(v_drain))
    v_ds_peak_v = float(v_drain[idx_pk])
    t_vds_pk_ms = float(ts[idx_pk] * 1e3)
    v_drain_coil_pk_v = float(np.max(v_drain_coil))
    v_24_coil_at_pk_v = float(v_24_coil[idx_pk])
    v_clamp_at_pk_v = float(v_clamp[idx_pk])
    v_24_min_v = float(np.min(v_24))
    i_zen_peak_a = float(np.max(np.abs(i_zen)))

    # Decay after turn-off at t=16.0 ms
    off_mask = ts >= 16.0e-3
    ts_off = ts[off_mask]
    ic_off = i_coil[off_mask]
    idx_50 = np.where(ic_off <= 0.050)[0]
    idx_10 = np.where(ic_off <= 0.010)[0]
    t_decay_50ma_ms = float((ts_off[idx_50[0]] - 16.0e-3) * 1e3) if len(idx_50) else float("nan")
    t_decay_10ma_ms = float((ts_off[idx_10[0]] - 16.0e-3) * 1e3) if len(idx_10) else float("nan")

    # Zener peak power & dissipated energy (voltage across D2 = drain_coil - clamp_a; approx drain_pcb - clamp_a)
    p_zen = np.abs((v_drain_coil - v_clamp) * i_zen)
    p_zen_peak_w = float(np.max(p_zen))
    e_zen_mj = float(np.trapezoid(p_zen[off_mask], ts_off) * 1e3) if hasattr(np, "trapezoid") else float(np.trapz(p_zen[off_mask], ts_off) * 1e3)

    # Ground-bounce & magnetic EMI pickup
    star_bounce_mv = float(np.max(np.abs(v_agnd_star)) * 1e3)
    star_adc_glitch_mv = float(np.max(np.abs(v1_adc - 1.65)) * 1e3)
    bad_bounce_mv = float(np.max(np.abs(v_agnd_bad)) * 1e3)
    bad_adc_glitch_mv = float(np.max(np.abs(v2_adc - 1.65)) * 1e3)
    ts0_us = float(ts[0] * 1e6)
    v24_t0_v = float(v_24[0])
    v1_adc_t0_v = float(v1_adc[0])
    v2_adc_t0_v = float(v2_adc[0])

    # Cleanup scratch wrdata files
    for tmp in (cmrr_dat, pwl_dat, sol_dat):
        tmp.unlink(missing_ok=True)

    cmrr_norld_50 = interp_at(freq, cmrr_norld_db, 50.0)
    cmrr_norld_60 = interp_at(freq, cmrr_norld_db, 60.0)
    cmrr_rld_50 = interp_at(freq, cmrr_rld_db, 50.0)
    cmrr_rld_60 = interp_at(freq, cmrr_rld_db, 60.0)
    cmrr_ic_50 = interp_at(freq, cmrr_ic_db, 50.0)
    rld_body_supp_50_db = float(20.0 * math.log10(max(interp_at(freq, vm_body_a, 50.0), 1e-12) / max(interp_at(freq, vm_body_b, 50.0), 1e-12)))

    checks = {
        "rev2_passive_mismatch_wall_exposed_lt_90db": bool(cmrr_norld_50 < 90.0),
        "rev2p1_active_rld_cmrr_50hz_above_90db": bool(cmrr_rld_50 >= 90.0),
        "rev2p1_active_rld_cmrr_60hz_above_90db": bool(cmrr_rld_60 >= 90.0),
        "rld_loop_phase_margin_above_45deg": bool(not math.isnan(pm_deg) and pm_deg >= 45.0),
        "rev1_dc_offset_150mv_clip_exposed": bool(r1_clip_frac >= 0.90),
        "pwl_transient_complete_no_abort": bool(t_pwl_end_s >= 4.95),
        "solenoid_transient_complete_no_abort": bool(t_sol_end_ms >= 27.5),
        "solenoid_dc_op_v24_initialized": bool(23.5 <= v24_t0_v <= 24.5),
        "solenoid_dc_op_adc_initialized": bool(abs(v1_adc_t0_v - 1.65) <= 0.01 and abs(v2_adc_t0_v - 1.65) <= 0.01),
        "rev2_cgs2_rebound_exposed_gt_165mv": bool(ac_end_err_mv > 165.0),
        "rev2p1_dc_stage2_rise_recovery_inside_50ms": bool(d_settle_10pct_ms <= 50.0 and d_end_err_mv <= 165.0),
        "rev2p1_dc_stage2_drop_recovery_inside_50ms": bool(d_drop_settle_10pct_ms <= 50.0),
        "boot_failsafe_vgs_below_0p8v": bool(boot_vgs_v < 0.8),
        "irlz44n_vds_peak_below_55v": bool(v_ds_peak_v < 55.0),
        "solenoid_tdecay_50ma_measured_below_6ms": bool(not math.isnan(t_decay_50ma_ms) and t_decay_50ma_ms <= 6.0),
        "zener_1n5355b_pulse_power_below_40w_soa": bool(p_zen_peak_w <= 40.0),
        "star_nt1_beats_shared_pgnd_bounce": bool(star_bounce_mv < bad_bounce_mv),
        "star_nt1_adc_glitch_below_10mv": bool(star_adc_glitch_mv < 10.0),
    }

    report["pass"] = all(checks.values())
    report["checks"] = checks
    report["cmrr_ac"] = {
        "mismatch_ohms": "10k vs 100k (delta=90k)",
        "lead_cap_pf_each": 10.0,
        "ic_only_cmrr_50hz_db": round(cmrr_ic_50, 2),
        "rev2_no_rld_cmrr_50hz_db": round(cmrr_norld_50, 2),
        "rev2_no_rld_cmrr_60hz_db": round(cmrr_norld_60, 2),
        "rev2p1_active_rld_cmrr_50hz_db": round(cmrr_rld_50, 2),
        "rev2p1_active_rld_cmrr_60hz_db": round(cmrr_rld_60, 2),
        "rld_body_suppression_50hz_db": round(rld_body_supp_50_db, 2),
        "rld_unity_gain_hz": round(f_ugb_hz, 1) if not math.isnan(f_ugb_hz) else None,
        "rld_phase_margin_deg": round(pm_deg, 1) if not math.isnan(pm_deg) else None,
    }
    report["pwl_motion_artifact"] = {
        "rev1_150mv_offset_clip_pct": round(r1_clip_frac * 100.0, 2),
        "rev2_ina_stage1_swing_v": round(r2_ina_swing_v, 4),
        "rev2_rest_adc_std_mv": round(r2_pre_std_mv, 3),
        "rev2_active_adc_std_mv": round(r2_act_std_mv, 3),
        "artifact_step_mv": 25.0,
        "artifact_duration_ms": 50.0,
        "artifact_stage2_peak_v": round(ac_peak_v, 3),
        "artifact_recovery_10pct_fs_ms": round(settle_10pct_ms, 2),
        "artifact_recovery_5pct_fs_ms": round(settle_5pct_ms, 2),
        "artifact_edge_err_at_49p5ms_mv": round(ac_end_err_mv, 1),
        "artifact_drop_recovery_10pct_fs_ms": round(drop_settle_10pct_ms, 2),
        "t_pwl_end_s": round(t_pwl_end_s, 4),
        "rev2p1_dc_stage2_rise_recovery_10pct_fs_ms": round(d_settle_10pct_ms, 2),
        "rev2p1_dc_stage2_edge_err_at_49p5ms_mv": round(d_end_err_mv, 1),
        "rev2p1_dc_stage2_drop_recovery_10pct_fs_ms": round(d_drop_settle_10pct_ms, 2),
    }
    report["solenoid_tdecay_isolation"] = {
        "kick_duration_ms": 15.0,
        "boot_vgs_v": round(boot_vgs_v, 4),
        "i_coil_peak_a": round(i_peak_a, 4),
        "v_ds_peak_v": round(v_ds_peak_v, 3),
        "t_at_vds_peak_ms": round(t_vds_pk_ms, 4),
        "v_drain_coil_peak_v": round(v_drain_coil_pk_v, 3),
        "v_24_coil_at_peak_v": round(v_24_coil_at_pk_v, 3),
        "v_clamp_at_peak_v": round(v_clamp_at_pk_v, 3),
        "i_coil_16ms_a": round(i_coil_16ms_a, 4),
        "i_zen_peak_a": round(i_zen_peak_a, 4),
        "v_24v_min_v": round(v_24_min_v, 3),
        "t_decay_50ma_ms": round(t_decay_50ma_ms, 3) if not math.isnan(t_decay_50ma_ms) else None,
        "t_decay_10ma_ms": round(t_decay_10ma_ms, 3) if not math.isnan(t_decay_10ma_ms) else None,
        "p_zener_peak_w": round(p_zen_peak_w, 2),
        "e_zener_mj": round(e_zen_mj, 2),
        "star_nt1_agnd_bounce_mv": round(star_bounce_mv, 3),
        "star_nt1_adc_glitch_mv": round(star_adc_glitch_mv, 3),
        "shared_pgnd_agnd_bounce_mv": round(bad_bounce_mv, 3),
        "shared_pgnd_adc_glitch_mv": round(bad_adc_glitch_mv, 3),
        "t_sol_end_ms": round(t_sol_end_ms, 3),
        "t0_us": round(ts0_us, 4),
        "v24_t0_v": round(v24_t0_v, 4),
        "v1_adc_t0_v": round(v1_adc_t0_v, 5),
        "v2_adc_t0_v": round(v2_adc_t0_v, 5),
    }

    for p in (OUT_PROOFS, OUT_PORTAL):
        p.write_text(json.dumps(report, indent=2), encoding="utf-8")

    tag = "PASS" if report["pass"] else "FAIL"
    print(json.dumps({"pass": report["pass"], "checks": checks}, indent=2))
    print(
        f"[CMRR-PWL-ISO {tag}] CMRR(10k/100k,50Hz): NoRLD={cmrr_norld_50:.1f}dB -> RLD={cmrr_rld_50:.1f}dB (60Hz={cmrr_rld_60:.1f}dB, PM={pm_deg:.1f}deg) | "
        f"Rev1Clip={r1_clip_frac*100:.0f}% | ArtSettle10%={settle_10pct_ms:.1f}ms (edgeErr={ac_end_err_mv:.1f}mV, drop={drop_settle_10pct_ms:.1f}ms) | Rev2p1_DC={d_settle_10pct_ms:.1f}/{d_drop_settle_10pct_ms:.1f}ms (e={d_end_err_mv:.1f}mV, tPwl={t_pwl_end_s:.2f}s) | tSol={t_sol_end_ms:.1f}ms (t0={ts0_us:.2f}us, v24_0={v24_t0_v:.2f}V, a0={v1_adc_t0_v:.3f}/{v2_adc_t0_v:.3f}V) | "
        f"t_decay(50mA)={t_decay_50ma_ms:.2f}ms (10mA={t_decay_10ma_ms:.2f}ms), Vds={v_ds_peak_v:.2f}V (dcoil={v_drain_coil_pk_v:.2f}V, v24c={v_24_coil_at_pk_v:.2f}V, @t={t_vds_pk_ms:.3f}ms, Ic16={i_coil_16ms_a:.2f}A), Pzen={p_zen_peak_w:.1f}W (Ipk={i_zen_peak_a:.2f}A) | "
        f"Bounce: StarNT1={star_bounce_mv:.3f}mV (ADC={star_adc_glitch_mv:.3f}mV) vs Shared={bad_bounce_mv:.2f}mV (ADC={bad_adc_glitch_mv:.2f}mV)"
    )
    if not report["pass"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
