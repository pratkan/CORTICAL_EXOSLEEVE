import csv
import json
from pathlib import Path

PREDICTED_LOCK_MS = 7.22
PREDICTED_SLIP_MM_1000N = 0.17


def audit_bench_csv(csv_path: Path, is_template: bool = True) -> dict:
    rows = []
    with csv_path.open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({
                "trial_id": r["trial_id"],
                "poc_id": r["poc_id"],
                "v_drive_v": float(r["v_drive_v"]),
                "oil_temp_c": float(r["oil_temp_c"]),
                "applied_load_n": float(r["applied_load_n"]),
                "measured_lock_ms": float(r["measured_lock_ms"]),
                "measured_slip_mm": float(r["measured_slip_mm"]),
                "coil_peak_c": float(r["coil_peak_c"]),
                "weeping_observed": r["weeping_observed"].strip().upper() == "YES",
            })

    max_lock_ms = max(r["measured_lock_ms"] for r in rows)
    max_slip_mm = max(r["measured_slip_mm"] for r in rows)
    any_weep = any(r["weeping_observed"] for r in rows)
    mean_lock_ms = sum(r["measured_lock_ms"] for r in rows) / len(rows)
    sim_to_real_err_pct = abs(mean_lock_ms - PREDICTED_LOCK_MS) / PREDICTED_LOCK_MS * 100.0

    passed = (max_lock_ms < 30.0) and (max_slip_mm <= 0.50) and (not any_weep)
    report = {
        "gate": "GATE_6_SIM_TO_REAL_HIL",
        "data_status": "TEMPLATE_DRY_RUN" if is_template else "MEASURED_BENCH_HARDWARE",
        "trials_count": len(rows),
        "rk4_predicted_lock_ms": PREDICTED_LOCK_MS,
        "measured_mean_lock_ms": round(mean_lock_ms, 2),
        "measured_max_lock_ms": round(max_lock_ms, 2),
        "measured_max_slip_mm": round(max_slip_mm, 3),
        "sim_to_real_latency_delta_pct": round(sim_to_real_err_pct, 1),
        "seal_weeping_detected": any_weep,
        "pass": passed,
        "trials": rows,
    }
    Path("proofs").mkdir(exist_ok=True)
    Path("proofs/hil_bench_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


if __name__ == "__main__":
    live_csv = Path("verification/hil/bench_measurements_live.csv")
    if live_csv.exists():
        rep = audit_bench_csv(live_csv, is_template=False)
    else:
        rep = audit_bench_csv(Path("verification/hil/bench_measurements_template.csv"), is_template=True)
    print(json.dumps({k: v for k, v in rep.items() if k != "trials"}, indent=2))
