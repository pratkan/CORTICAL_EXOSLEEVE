import argparse
import hashlib
import json
import re
import urllib.request
from pathlib import Path

import numpy as np
from scipy.signal import resample_poly

BASE_URL = "https://physionet.org/files/grabmyo/1.1.0"
DATASET_DOI = "10.13026/89dm-f662"
PARTICIPANTS = [1, 2, 3, 4, 5, 6]
# GRABMyo v1.1.0: gesture17 = Rest, gesture12/16 = strong forearm active contractions
GESTURES = [17, 12, 16]
TRIALS = [1, 2, 3]
BIPOLAR_PAIRS = [("F1", "F2"), ("F3", "F4"), ("F5", "F6"), ("F7", "F8")]

OUT_DIR = Path("verification/dsp/data")
NPZ_PATH = OUT_DIR / "grabmyo_v110_bipolar_1khz.npz"
PROV_PATH = OUT_DIR / "grabmyo_provenance.json"


def fetch_bytes(url: str) -> bytes:
    req = urllib.request.Request(
        url,
        headers={"User-Agent": "CorticalExosleeve-ASME-VV40/1.0 (+https://github.com/pratkan/CORTICAL_EXOSLEEVE)"},
    )
    with urllib.request.urlopen(req, timeout=30) as resp:
        return resp.read()


def parse_wfdb_hea(hea_text: str):
    lines = [ln.strip() for ln in hea_text.splitlines() if ln.strip() and not ln.strip().startswith("#")]
    rec_parts = lines[0].split()
    n_sig = int(rec_parts[1])
    fs = float(rec_parts[2].split("/")[0])
    n_samples = int(rec_parts[3])

    channels = []
    for idx in range(1, 1 + n_sig):
        parts = lines[idx].split()
        gain_field = parts[2]
        m = re.match(r"^([+-]?\d+(?:\.\d+)?)(?:\(([+-]?\d+)\))?", gain_field)
        gain = float(m.group(1)) if m else 200.0
        baseline = float(m.group(2)) if (m and m.group(2) is not None) else 0.0
        label = parts[-1] if len(parts) >= 9 else f"CH{idx}"
        channels.append({"index": idx - 1, "label": label, "gain": gain, "baseline": baseline})
    return fs, n_samples, n_sig, channels


def decode_bipolar_1khz(dat_bytes: bytes, fs: float, n_samples: int, n_sig: int, channels: list):
    raw = np.frombuffer(dat_bytes, dtype="<i2")
    expected = n_samples * n_sig
    if raw.size != expected:
        raise ValueError(f"Unexpected WFDB sample count: {raw.size} != {expected}")
    mat = raw.reshape((n_samples, n_sig)).astype(np.float64)

    ch_map = {c["label"]: c for c in channels}
    bipolar_list = []
    for pos_lbl, neg_lbl in BIPOLAR_PAIRS:
        if pos_lbl in ch_map and neg_lbl in ch_map:
            cp, cn = ch_map[pos_lbl], ch_map[neg_lbl]
            vp = (mat[:, cp["index"]] - cp["baseline"]) / cp["gain"]
            vn = (mat[:, cn["index"]] - cn["baseline"]) / cn["gain"]
            diff_mv = vp - vn
        else:
            diff_mv = np.zeros(n_samples, dtype=np.float64)
        # Resample exact 2048 Hz -> 1000 Hz (ratio 125 / 256)
        ds = resample_poly(diff_mv, 125, 256).astype(np.float32)
        bipolar_list.append(ds)
    return np.stack(bipolar_list, axis=0)  # shape: (4, ~5000)


def main():
    parser = argparse.ArgumentParser(description="Fetch real PhysioNet GRABMyo v1.1.0 forearm sEMG benchmark")
    parser.add_argument("--redownload", action="store_true", help="Force fresh download from PhysioNet")
    args = parser.parse_args()

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if NPZ_PATH.exists() and PROV_PATH.exists() and not args.redownload:
        prov = json.loads(PROV_PATH.read_text(encoding="utf-8"))
        print(f"[CACHE HIT] {NPZ_PATH} ({prov['total_trials']} real human trials, SHA256={prov['cache_npz_sha256'][:16]}...)")
        return

    arrays = {}
    records = []
    print(f"[FETCH] Downloading real human forearm sEMG from PhysioNet GRABMyo v1.1.0 (DOI: {DATASET_DOI})...")
    for p in PARTICIPANTS:
        for g in GESTURES:
            for t in TRIALS:
                stem = f"session1_participant{p}_gesture{g}_trial{t}"
                rel_dir = f"Session1/session1_participant{p}"
                hea_url = f"{BASE_URL}/{rel_dir}/{stem}.hea"
                dat_url = f"{BASE_URL}/{rel_dir}/{stem}.dat"

                hea_bytes = fetch_bytes(hea_url)
                dat_bytes = fetch_bytes(dat_url)
                fs, n_samples, n_sig, channels = parse_wfdb_hea(hea_bytes.decode("utf-8", errors="replace"))
                bipolar_1khz = decode_bipolar_1khz(dat_bytes, fs, n_samples, n_sig, channels)

                key = f"p{p}_g{g}_t{t}"
                arrays[key] = bipolar_1khz
                records.append({
                    "key": key,
                    "participant": p,
                    "gesture": g,
                    "is_rest": bool(g == 17),
                    "trial": t,
                    "orig_fs_hz": fs,
                    "resampled_fs_hz": 1000.0,
                    "samples_1khz": int(bipolar_1khz.shape[1]),
                    "hea_sha256": hashlib.sha256(hea_bytes).hexdigest(),
                    "dat_sha256": hashlib.sha256(dat_bytes).hexdigest(),
                    "source_url": dat_url,
                })
        print(f"  [OK] Participant {p}: {len(GESTURES)*len(TRIALS)} trials verified & resampled to 1 kHz")

    np.savez_compressed(NPZ_PATH, **arrays)
    npz_sha = hashlib.sha256(NPZ_PATH.read_bytes()).hexdigest()
    prov = {
        "dataset": "PhysioNet GRABMyo v1.1.0 (Gesture Recognition and Biometrics ElectroMyogram)",
        "citation": "Pradhan A, He J, Jiang N. Scientific Data 9:733 (2022)",
        "doi": DATASET_DOI,
        "license": "CC-BY-4.0",
        "bipolar_pairs": [f"{a}-{b}" for a, b in BIPOLAR_PAIRS],
        "participants": PARTICIPANTS,
        "gestures_active": [g for g in GESTURES if g != 17],
        "gesture_rest": 17,
        "total_trials": len(records),
        "total_duration_s": round(sum(r["samples_1khz"] for r in records) / 1000.0, 2),
        "cache_npz_sha256": npz_sha,
        "records": records,
    }
    PROV_PATH.write_text(json.dumps(prov, indent=2), encoding="utf-8")
    print(f"[DONE] Saved {NPZ_PATH} ({NPZ_PATH.stat().st_size/1024:.1f} KB, SHA256={npz_sha[:16]}...)")


if __name__ == "__main__":
    main()
