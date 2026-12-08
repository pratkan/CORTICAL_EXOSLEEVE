import json
from pathlib import Path


def count_violations(report_path: Path, is_erc: bool) -> tuple[int, int]:
    if not report_path.exists():
        return -1, -1
    data = json.loads(report_path.read_text(encoding="utf-8"))
    errors = 0
    warnings = 0
    if is_erc:
        for sheet in data.get("sheets", []):
            for v in sheet.get("violations", []):
                if v.get("severity") == "error":
                    errors += 1
                elif v.get("severity") == "warning":
                    warnings += 1
    else:
        for key in ("violations", "unconnected_items", "schematic_parity"):
            for v in data.get(key, []):
                if v.get("severity") == "error" or key == "unconnected_items":
                    errors += 1
                elif v.get("severity") == "warning":
                    warnings += 1
    return errors, warnings


def main():
    erc_err, erc_warn = count_violations(Path("proofs/erc_raw.json"), is_erc=True)
    drc_err, drc_warn = count_violations(Path("proofs/drc_raw.json"), is_erc=False)

    summary = {
        "erc_errors": erc_err,
        "erc_warnings": erc_warn,
        "drc_errors": drc_err,
        "drc_warnings": drc_warn,
        "pass": (erc_err == 0 and drc_err == 0),
    }
    Path("proofs/ecad_report.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    assert summary["pass"], f"ECAD Gate Failed: {summary}"


if __name__ == "__main__":
    main()
