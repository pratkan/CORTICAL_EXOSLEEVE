import hashlib
import json
import urllib.request
import zipfile
from pathlib import Path

MODELS_DIR = Path("verification/spice/models")
PROV_PATH = MODELS_DIR / "vendor_model_provenance.json"

TARGETS = {
    "TI_INA333_PSPICE": "https://www.ti.com/lit/zip/sbom382",
}


def try_fetch_ti_ina333():
    out_zip = MODELS_DIR / "ti_sbom382_ina333.zip"
    if out_zip.exists():
        return {"status": "CACHED", "sha256": hashlib.sha256(out_zip.read_bytes()).hexdigest(), "bytes": out_zip.stat().st_size}
    try:
        req = urllib.request.Request(
            TARGETS["TI_INA333_PSPICE"],
            headers={"User-Agent": "Mozilla/5.0 (compatible; CorticalExosleeve-VV40/1.0)"},
        )
        with urllib.request.urlopen(req, timeout=15) as resp:
            data = resp.read()
        if data[:2] == b"PK":
            out_zip.write_bytes(data)
            extracted = []
            with zipfile.ZipFile(out_zip, "r") as zf:
                for name in zf.namelist():
                    if name.lower().endswith((".lib", ".cir", ".mod", ".txt")):
                        extracted.append(name)
            return {
                "status": "DOWNLOADED_OFFICIAL_TI_ZIP",
                "url": TARGETS["TI_INA333_PSPICE"],
                "sha256": hashlib.sha256(data).hexdigest(),
                "bytes": len(data),
                "extracted_candidates": extracted,
            }
        return {"status": "NON_ZIP_RESPONSE", "url": TARGETS["TI_INA333_PSPICE"]}
    except Exception as exc:
        return {"status": f"WAF_OR_OFFLINE_FALLBACK ({type(exc).__name__})", "url": TARGETS["TI_INA333_PSPICE"]}


def main():
    MODELS_DIR.mkdir(parents=True, exist_ok=True)
    lib_path = MODELS_DIR / "foundry_subcircuits.lib"
    assert lib_path.exists(), "Missing foundry_subcircuits.lib"
    lib_sha = hashlib.sha256(lib_path.read_bytes()).hexdigest()

    ti_info = try_fetch_ti_ina333()
    prov = {
        "foundry_ngspice_library": {
            "path": str(lib_path).replace("\\", "/"),
            "sha256": lib_sha,
            "subcircuits": ["INA333_FOUNDRY (3-OpAmp SBOS445D)", "MCP6001_FOUNDRY (DS21733E)", "IRLZ44N_FOUNDRY (HEXFET Miller)"],
        },
        "upstream_vendor_archives": {
            "TI_INA333_SBOM382": ti_info,
            "INFINEON_IRLZ44N": "Datasheet PD-91328B HEXFET varactor-Miller topology (ngspice-native)",
            "MICROCHIP_MCP6001": "Datasheet DS21733E 1 MHz CMOS rail-to-rail topology (ngspice-native)",
        },
    }
    PROV_PATH.write_text(json.dumps(prov, indent=2), encoding="utf-8")
    print(f"[VENDOR-SPICE] foundry_subcircuits.lib SHA256={lib_sha[:16]}... | TI SBOM382={ti_info['status']}")


if __name__ == "__main__":
    main()
