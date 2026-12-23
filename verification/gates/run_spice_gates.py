import json
import re
import subprocess
from pathlib import Path
import numpy as np

try:
    from sch_to_spice import compile_netlists
except ImportError:
    from verification.gates.sch_to_spice import compile_netlists


def load_wrdata(path: Path) -> np.ndarray:
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        parts = line.strip().split()
        if not parts:
            continue
        try:
            rows.append([float(x) for x in parts])
        except ValueError:
            continue
    return np.array(rows, dtype=float)


def run_ngspice(cir_path: Path, expected_out: Path) -> str:
    expected_out.unlink(missing_ok=True)
    proc = subprocess.run(
        ["ngspice", "-b", str(cir_path)],
        capture_output=True,
        text=True,
    )
    if proc.returncode != 0 or not expected_out.exists():
        raise RuntimeError(
            f"ngspice failed for {cir_path} (exit={proc.returncode}).\n"
            f"--- STDOUT ---\n{proc.stdout}\n--- STDERR ---\n{proc.stderr}"
        )
    return proc.stdout


def main():
    Path("proofs").mkdir(exist_ok=True)

    # Step 0: Compile SPICE netlists directly from hardware/pcb/CORTICAL_EXOSLEEVE.kicad_sch
    sch_meta = compile_netlists()

    # Step 1: Run Schematic-Compiled AFE AC Analysis
    afe_cir = Path("verification/spice/generated_afe.cir")
    afe_out = Path("verification/spice/afe_bode.txt")
    run_ngspice(afe_cir, afe_out)
    afe_data = load_wrdata(afe_out)
    freq = afe_data[:, 0]
    mag_db = afe_data[:, 1]
    phase_rad = np.unwrap(afe_data[:, 2])

    omega = 2.0 * np.pi * freq
    group_delay_ms = -np.gradient(phase_rad, omega) * 1000.0
    has_stage2 = bool(sch_meta.get("has_stage2", False))
    semg_mask = (freq >= 20.0) & (freq <= 450.0)
    gd_80_mask = (freq >= 80.0) & (freq <= 450.0)
    max_gd_ms = float(np.max(group_delay_ms[semg_mask]))
    max_gd_80_450_ms = float(np.max(group_delay_ms[gd_80_mask]))
    f_hpf_hz = float(sch_meta.get("f_hpf_hz", 0.0))
    f_aaf_hz = float(sch_meta.get("f_aaf_hz", 159.15))

    if has_stage2:
        idx_peak = int(np.argmax(mag_db))
        passband_gain_db = float(mag_db[idx_peak])
        f_peak_hz = float(freq[idx_peak])
        lo_mask = freq <= f_peak_hz
        hi_mask = freq >= f_peak_hz
        f_low_3db_hz = float(freq[lo_mask][int(np.argmin(np.abs(mag_db[lo_mask] - (passband_gain_db - 3.0103))))])
        f_high_3db_hz = float(freq[hi_mask][int(np.argmin(np.abs(mag_db[hi_mask] - (passband_gain_db - 3.0103))))])
        f_3db_hz = f_aaf_hz
    else:
        passband_gain_db = float(mag_db[0])
        f_peak_hz = float(freq[0])
        f_low_3db_hz = 0.0
        idx_3db = int(np.argmin(np.abs(mag_db - (passband_gain_db - 3.0103))))
        f_high_3db_hz = float(freq[idx_3db])
        f_3db_hz = f_high_3db_hz

    bode_idx = np.linspace(0, len(freq) - 1, min(80, len(freq)), dtype=int)
    bode_curve = [
        {
            "f_hz": round(float(freq[i]), 2),
            "mag_db": round(float(mag_db[i]), 2),
            "gd_ms": round(float(group_delay_ms[i]), 3),
        }
        for i in bode_idx
    ]

    # Step 2: Run Schematic-Compiled Valve Driver Transient
    drv_cir = Path("verification/spice/generated_driver.cir")
    drv_out = Path("verification/spice/valve_waveform.txt")
    run_ngspice(drv_cir, drv_out)
    drv_data = load_wrdata(drv_out)
    t_ms = drv_data[:, 0] * 1000.0
    v_gate = drv_data[:, 2]
    v_drain = drv_data[:, 3]
    v_24 = drv_data[:, 4]
    i_coil = drv_data[:, 5]
    i_zen = drv_data[:, 6]

    vds_peak_v = float(np.max(v_drain))
    on_mask = (t_ms >= 2.1) & (t_ms <= 5.9)
    vgs_on_v = float(np.max(v_gate[on_mask]))
    v_rail_min_v = float(np.min(v_24[(t_ms >= 2.0) & (t_ms <= 6.0)]))
    i_coil_peak_a = float(np.max(i_coil))
    p_zener_peak_w = float(np.max(np.abs(i_zen) * 18.0))

    off_mask = t_ms >= 6.0
    off_t = t_ms[off_mask]
    off_i = i_coil[off_mask]
    below = np.where(off_i <= 0.05)[0]
    flux_decay_ms = float(off_t[below[0]] - 6.0) if len(below) > 0 else 6.0

    wf_idx = np.linspace(0, len(t_ms) - 1, min(160, len(t_ms)), dtype=int)
    waveform = [
        {
            "t_ms": round(float(t_ms[i]), 3),
            "v_gate": round(float(v_gate[i]), 2),
            "v_drain": round(float(v_drain[i]), 2),
            "v_24": round(float(v_24[i]), 2),
            "i_coil_ma": round(float(i_coil[i] * 1000.0), 1),
        }
        for i in wf_idx
    ]

    # Step 3: Starved C3 Cap Sensitivity Proof (22 uF vs schematic's C3=1000 uF)
    starved_cir = Path("verification/spice/_starved_temp.cir")
    starved_out = Path("verification/spice/_starved_wf.txt")
    starved_text = re.sub(
        r"^C3\s+v24\s+0\s+\S+",
        "C3      v24  0 22e-6",
        drv_cir.read_text(encoding="utf-8"),
        flags=re.MULTILINE,
    ).replace("valve_waveform.txt", "_starved_wf.txt")
    starved_cir.write_text(starved_text, encoding="utf-8")
    run_ngspice(starved_cir, starved_out)
    starved_data = load_wrdata(starved_out)
    starved_v24_min = float(np.min(starved_data[:, 4]))
    starved_cir.unlink(missing_ok=True)
    starved_out.unlink(missing_ok=True)


    # Step 3B: High-Z ESP32-S3 Boot Fail-Safe Proof (V_pwm disconnected, R8 pull-up active)
    boot_cir = Path("verification/spice/_boot_temp.cir")
    boot_out = Path("verification/spice/_boot_wf.txt")
    boot_text = re.sub(
        r"^V_pwm\s+valve_pwm\s+0\s+.*$",
        "R_hiz   valve_pwm 0 100Meg",
        drv_cir.read_text(encoding="utf-8"),
        flags=re.MULTILINE,
    ).replace("valve_waveform.txt", "_boot_wf.txt")
    boot_cir.write_text(boot_text, encoding="utf-8")
    run_ngspice(boot_cir, boot_out)
    boot_data = load_wrdata(boot_out)
    boot_vgs_v = float(np.max(boot_data[:, 2]))
    boot_cir.unlink(missing_ok=True)
    boot_out.unlink(missing_ok=True)

    if has_stage2:
        afe_pass = (
            (18.0 <= f_hpf_hz <= 21.0)
            and (150.0 <= f_aaf_hz <= 170.0)
            and (14.0 <= f_low_3db_hz <= 22.0)
            and (165.0 <= f_high_3db_hz <= 215.0)
            and (51.5 <= passband_gain_db <= 55.0)
            and (max_gd_ms <= 8.0)
            and (max_gd_80_450_ms <= 2.0)
        )
    else:
        afe_pass = (150.0 <= f_3db_hz <= 170.0) and (max_gd_ms <= 2.0)
    pwr_pass = (vds_peak_v < 48.0) and (vgs_on_v >= 4.5) and (flux_decay_ms <= 3.0) and (boot_vgs_v < 0.8)

    report = {
        "schematic_coupled": True,
        "schematic_audit": sch_meta,
        "gate_02_afe": {
            "has_stage2": has_stage2,
            "ina333_gain_vv": sch_meta["ina333_gain_vv"],
            "stage2_gain_vv": sch_meta.get("stage2_gain_vv", 1.0),
            "total_gain_vv": sch_meta.get("total_gain_vv", sch_meta["ina333_gain_vv"]),
            "asymptotic_gain_db": sch_meta.get("total_gain_db", sch_meta["ina333_gain_db"]),
            "aaf_r9_ohms": sch_meta["aaf_r9_ohms"],
            "aaf_c4_nf": sch_meta["aaf_c4_nf"],
            "driver_r6_ohms": sch_meta["driver_r6_ohms"],
            "passband_gain_db": round(passband_gain_db, 2),
            "f_peak_hz": round(f_peak_hz, 2),
            "f_hpf_hz": round(f_hpf_hz, 2),
            "f_aaf_hz": round(f_aaf_hz, 2),
            "f_low_3db_hz": round(f_low_3db_hz, 2),
            "f_high_3db_hz": round(f_high_3db_hz, 2),
            "f_3db_hz": round(f_3db_hz, 2),
            "max_group_delay_ms": round(max_gd_ms, 3),
            "max_group_delay_80_450_ms": round(max_gd_80_450_ms, 3),
            "pass": afe_pass,
            "bode_curve": bode_curve,
        },
        "gate_03_power": {
            "vds_peak_v": round(vds_peak_v, 2),
            "vds_margin_pct": round((1.0 - vds_peak_v / 55.0) * 100.0, 1),
            "vgs_on_v": round(vgs_on_v, 2),
            "boot_vgs_v": round(boot_vgs_v, 3),
            "v_rail_min_1000u_v": round(v_rail_min_v, 2),
            "v_rail_min_22u_v": round(starved_v24_min, 2),
            "i_coil_peak_a": round(i_coil_peak_a, 3),
            "flux_decay_ms": round(flux_decay_ms, 2),
            "p_zener_peak_w": round(p_zener_peak_w, 2),
            "pass": pwr_pass,
            "waveform": waveform,
        },
    }

    Path("proofs/spice_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({
        "schematic_coupled": True,
        "has_stage2": has_stage2,
        "ina333_gain_vv": sch_meta["ina333_gain_vv"],
        "stage2_gain_vv": sch_meta.get("stage2_gain_vv", 1.0),
        "total_gain_vv": sch_meta.get("total_gain_vv", sch_meta["ina333_gain_vv"]),
        "aaf_r9_ohms": sch_meta["aaf_r9_ohms"],
        "aaf_c4_nf": sch_meta["aaf_c4_nf"],
        "driver_r6_ohms": sch_meta["driver_r6_ohms"],
        "bom_warnings": sch_meta["bom_warnings"],
        "afe_pass": afe_pass,
        "passband_gain_db": report["gate_02_afe"]["passband_gain_db"],
        "f_hpf_hz": report["gate_02_afe"]["f_hpf_hz"],
        "f_aaf_hz": report["gate_02_afe"]["f_aaf_hz"],
        "f_low_3db_hz": report["gate_02_afe"]["f_low_3db_hz"],
        "f_high_3db_hz": report["gate_02_afe"]["f_high_3db_hz"],
        "f_3db_hz": report["gate_02_afe"]["f_3db_hz"],
        "max_group_delay_ms": report["gate_02_afe"]["max_group_delay_ms"],
        "max_group_delay_80_450_ms": report["gate_02_afe"]["max_group_delay_80_450_ms"],
        "pwr_pass": pwr_pass,
        "vds_peak_v": report["gate_03_power"]["vds_peak_v"],
        "boot_vgs_v": report["gate_03_power"]["boot_vgs_v"],
        "v_rail_min_1000u_v": report["gate_03_power"]["v_rail_min_1000u_v"],
        "v_rail_min_22u_v": report["gate_03_power"]["v_rail_min_22u_v"],
    }, indent=2))
    assert afe_pass and pwr_pass, "SPICE Verification Gate Failed!"


if __name__ == "__main__":
    main()
