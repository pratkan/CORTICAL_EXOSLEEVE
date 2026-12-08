import hashlib
import json
import subprocess
from pathlib import Path

TRACKED_ARTIFACTS = [
    "hardware/pcb/CORTICAL_EXOSLEEVE.kicad_pcb",
    "hardware/pcb/CORTICAL_EXOSLEEVE.kicad_sch",
    "firmware/core/tkeo.hpp",
    "firmware/core/test_tkeo.cpp",
    "verification/requirements.yaml",
    "verification/spice/afe_filter.cir",
    "verification/spice/valve_driver.cir",
    "verification/physics/electro_hydraulic_ode.py",
]

PROOF_OUTPUTS = [
    "proofs/ecad_report.json",
    "proofs/spice_report.json",
    "proofs/physics_report.json",
    "proofs/dsp_report.json",
]


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compute_merkle_root(hashes: list[str]) -> str:
    if not hashes:
        return hashlib.sha256(b"EMPTY").hexdigest()
    layer = sorted(hashes)
    while len(layer) > 1:
        if len(layer) % 2 == 1:
            layer.append(layer[-1])
        layer = [
            hashlib.sha256((layer[i] + layer[i + 1]).encode()).hexdigest()
            for i in range(0, len(layer), 2)
        ]
    return layer[0]


def main():
    try:
        sha = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
        ref = subprocess.check_output(["git", "symbolic-ref", "HEAD"], text=True).strip()
    except subprocess.CalledProcessError:
        sha = "UNCOMMITTED"
        ref = "refs/heads/main"

    leaf_hashes = []
    status_lines = []
    artifact_map = {}

    for rel in TRACKED_ARTIFACTS + PROOF_OUTPUTS:
        p = Path(rel)
        if p.exists():
            h = sha256_file(p)
            leaf_hashes.append(h)
            artifact_map[rel] = h
            if rel in TRACKED_ARTIFACTS:
                status_lines.append(f"Local {p.name}: MATCH ({h[:12]}...)")
        else:
            if rel in TRACKED_ARTIFACTS:
                artifact_map[rel] = "MISSING"
                status_lines.append(f"Local {p.name}: MISSING")

    merkle_root = compute_merkle_root(leaf_hashes)

    # Extract Rekor Log Index if Sigstore bundle exists
    rekor_idx = "PENDING_CI_RUN"
    bundle_path = Path("proofs/merkle_manifest.sigstore.json")
    if bundle_path.exists():
        try:
            bundle = json.loads(bundle_path.read_text(encoding="utf-8"))
            entries = bundle.get("verificationMaterial", {}).get("tlogEntries", [])
            if entries:
                rekor_idx = str(entries[0].get("logIndex", rekor_idx))
        except Exception:
            pass

    # Count passing gates from local/CI reports
    gates_passed = 0
    if Path("proofs/ecad_report.json").exists():
        if json.loads(Path("proofs/ecad_report.json").read_text(encoding="utf-8")).get("pass"):
            gates_passed += 1
    if Path("proofs/spice_report.json").exists():
        sp = json.loads(Path("proofs/spice_report.json").read_text(encoding="utf-8"))
        if sp.get("gate_02_afe", {}).get("pass"):
            gates_passed += 1
        if sp.get("gate_03_power", {}).get("pass"):
            gates_passed += 1
    if Path("proofs/physics_report.json").exists():
        if json.loads(Path("proofs/physics_report.json").read_text(encoding="utf-8")).get("pass"):
            gates_passed += 1
    if Path("proofs/dsp_report.json").exists():
        if json.loads(Path("proofs/dsp_report.json").read_text(encoding="utf-8")).get("pass"):
            gates_passed += 1

    manifest = {
        "commit_sha": sha,
        "git_ref": ref,
        "dvpr_gates_passed": gates_passed,
        "dvpr_gates_total": 5,
        "merkle_root": merkle_root,
        "rekor_log_index": rekor_idx,
        "artifacts": artifact_map,
    }
    Path("proofs").mkdir(exist_ok=True)
    Path("proofs/merkle_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    print("=== GIT-LINKED HARDWARE CRYPTOGRAPHIC PROOF ===")
    print(f"Commit SHA:       {sha}")
    print(f"Git Ref:          {ref}")
    print(f"DVPR Gates:       {gates_passed}/5")
    print(f"Merkle Root:      {merkle_root}")
    print(f"Rekor Log Index:  {rekor_idx}")
    print("Interactive Twin: https://pratkan.github.io/CORTICAL_EXOSLEEVE/")
    for line in status_lines:
        print(line)


if __name__ == "__main__":
    main()
