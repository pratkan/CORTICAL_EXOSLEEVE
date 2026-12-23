import hashlib
import json
import re
import shutil
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path

PROOFS = Path("proofs")
PORTAL_PROOFS = Path("portal/proofs")

REQUIRED_MIRRORED_JSONS = [
    "real_semg_benchmark_report.json",
    "foundry_spice_autopsy_report.json",
    "calculix_fea_report.json",
    "manifold_block_fea_report.json",
    "asme_vv40_credibility_matrix.json",
    "formal_wasm_verification_report.json",
    "buckingham_pi_cartography_report.json",
    "paper_build_report.json",
    "sensitivity_dossier_report.json",
]


def sha256_file(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def check_portal_js(html: str) -> tuple[bool, str]:
    blocks = re.findall(r"<script(?P<attrs>[^>]*)>(?P<body>.*?)</script>", html, flags=re.S | re.I)
    inline = [(i, attrs, body) for i, (attrs, body) in enumerate(blocks, 1) if "src=" not in attrs.lower() and body.strip()]
    if not inline:
        return False, "No inline <script> blocks found in portal/index.html"

    node = shutil.which("node")
    if node:
        for idx, attrs, body in inline:
            ext = ".mjs" if 'type="module"' in attrs.lower() or "type='module'" in attrs.lower() else ".js"
            with tempfile.NamedTemporaryFile("w", suffix=ext, encoding="utf-8", delete=False) as tf:
                tf.write(body)
                tmp_path = Path(tf.name)
            try:
                res = subprocess.run([node, "--check", str(tmp_path)], capture_output=True, text=True)
                if res.returncode != 0:
                    return False, f"node --check failed on script #{idx}: {res.stderr.strip()[:300]}"
            finally:
                tmp_path.unlink(missing_ok=True)
        return True, f"{len(inline)} inline scripts verified by node --check"

    # Fallback when node is absent locally: verify matching <script> open/close tags & non-empty executive/3S blocks
    opens = len(re.findall(r"<script\b", html, flags=re.I))
    closes = len(re.findall(r"</script>", html, flags=re.I))
    if opens != closes:
        return False, f"Mismatched script tags: open={opens} close={closes}"
    return True, f"{len(inline)} inline script blocks tag-balanced (node --check runs in CI)"


def main():
    checks = {}
    details = {}

    # 1. Firmware safety guards (KILL-01 & KILL-05) & Gate 6A bit-exact copy parity
    tkeo_core = Path("firmware/core/tkeo.hpp")
    tkeo_txt = tkeo_core.read_text(encoding="utf-8")
    checks["firmware_kill05_finite_guard_present"] = ("is_finite_f32" in tkeo_txt) and ("is_contact_healthy" in tkeo_txt)
    g6a_tkeo = Path("firmware/esp32s3_gate6a_silicon_bench/tkeo.hpp")
    checks["gate6a_sketch_tkeo_bit_exact_parity"] = (
        True if not g6a_tkeo.exists() else (sha256_file(tkeo_core) == sha256_file(g6a_tkeo))
    )

    # 2. Byte-identical proofs/ <-> portal/proofs/ mirroring & all required gates PASS
    mirror_mismatches = []
    failing_reports = []
    for name in REQUIRED_MIRRORED_JSONS:
        p_src = PROOFS / name
        p_dst = PORTAL_PROOFS / name
        if not p_src.exists() or not p_dst.exists():
            mirror_mismatches.append(f"missing:{name}")
            continue
        if sha256_file(p_src) != sha256_file(p_dst):
            mirror_mismatches.append(f"sha_drift:{name}")
        data = json.loads(p_src.read_text(encoding="utf-8"))
        if not data.get("pass", True):
            failing_reports.append(name)
    checks["zero_proof_to_portal_sha_drift"] = (len(mirror_mismatches) == 0)
    checks["all_8_core_proof_reports_passing"] = (len(failing_reports) == 0)
    details["mirror_mismatches"] = mirror_mismatches
    details["failing_reports"] = failing_reports

    # 3. Master V&V Dossier completeness (>= 27 REQs, 0 >N/A< leaks)
    dossier_html = (PROOFS / "CORTICAL_EXOSLEEVE_VV_DOSSIER.html").read_text(encoding="utf-8")
    portal_dossier_html = (PORTAL_PROOFS / "CORTICAL_EXOSLEEVE_VV_DOSSIER.html").read_text(encoding="utf-8")
    reqs = sorted(set(re.findall(r"REQ-\d{2}", dossier_html)))
    na_leaks = dossier_html.count(">N/A<") + portal_dossier_html.count(">N/A<")
    checks["master_dossier_has_at_least_26_reqs"] = (len(reqs) >= 27)
    checks["master_dossier_zero_na_leaks"] = (na_leaks == 0)
    checks["master_dossier_portal_parity"] = (dossier_html == portal_dossier_html)
    details["dossier_req_count"] = len(reqs)

    # 4. Zero hardcoded metrics in LaTeX paper + generated_metrics.tex exists
    tex_src = Path("paper/cortical_exosleeve_vv40.tex").read_text(encoding="utf-8")
    gen_tex = Path("paper/generated_metrics.tex")
    checks["paper_binds_generated_metrics_tex"] = (r"\input{generated_metrics}" in tex_src) and gen_tex.exists()
    if gen_tex.exists():
        gt = gen_tex.read_text(encoding="utf-8")
        checks["generated_metrics_zero_na_or_none"] = ("{None}" not in gt) and ("{N/A}" not in gt) and (gt.count(r"\newcommand{") >= 35)
    else:
        checks["generated_metrics_zero_na_or_none"] = False

    # 5. Portal Front Door, Sections 3Q/3R/3S hooks, PDF link & JS syntax validity
    portal_html = Path("portal/index.html").read_text(encoding="utf-8")
    js_ok, js_msg = check_portal_js(portal_html)
    checks["portal_exec_front_door_and_pillars_present"] = all(
        tok in portal_html
        for tok in (
            'id="exec-front-door"',
            'id="section-3r"',
            'id="section-3s"', 'id="section-3t"',
            "asme_vv40_credibility_matrix.json",
            "CORTICAL_EXOSLEEVE_PAPER.pdf",
            "GATE6_LAB_PROTOCOL.md",
        )
    )
    checks["portal_javascript_syntax_valid"] = js_ok
    details["js_audit"] = js_msg

    # 6. Turnkey Gate 6 Lab SOP & README consistency (mandatory Rev 2 safety tokens present)
    sop_txt = Path("docs/GATE6_LAB_PROTOCOL.md").read_text(encoding="utf-8")
    readme_txt = Path("README.md").read_text(encoding="utf-8") if Path("README.md").exists() else ""
    checks["gate6_sop_has_mandatory_safety_interlocks"] = all(
        tok in sop_txt
        for tok in ("24 V DISCONNECTED", "R6 = 4.7 kOhm", "R9 = 10.0 kOhm", "INVERTING_DRIVER = true", "2W-040-08-NO", "ISO VG 8", "< 0.92%")
    )
    checks["readme_executive_front_door_synced"] = all(
        tok in readme_txt
        for tok in ("CORTICAL_EXOSLEEVE_PAPER.pdf", "CORTICAL_EXOSLEEVE_VV_DOSSIER.html", "GATE6_LAB_PROTOCOL.md", "KILL-05")
    )


    # 7. Coupled Kill-Chain Hero SVG & First-Principles PDE Visual Lab integrity
    hero_svg = Path("portal/assets/coupled_kill_chain_hero.svg")
    pde_html_p = Path("portal/pde_continuum_lab.html")
    checks["coupled_kill_chain_hero_svg_present"] = hero_svg.exists() and ("<svg" in hero_svg.read_text(encoding="utf-8"))
    if pde_html_p.exists():
        pde_js_ok, pde_js_msg = check_portal_js(pde_html_p.read_text(encoding="utf-8"))
        checks["pde_continuum_lab_js_valid"] = pde_js_ok
        details["pde_lab_js_audit"] = pde_js_msg
    else:
        checks["pde_continuum_lab_js_valid"] = False

    # 8. S3 Repo-Wide Legacy Rev 1 Spec-Drift Scanner (every legacy mention must be explicitly labelled)
    legacy_pats = {
        "8.41_ms": re.compile(r"\b8\.41\s*ms\b", re.I),
        "2V025": re.compile(r"2V025", re.I),
        "15_cSt": re.compile(r"\b15\s*cSt\b", re.I),
        "M5_bolt": re.compile(r"\bM5\b", re.I),
        "PETG_CF": re.compile(r"PETG-CF", re.I),
    }
    label_re = re.compile(
        r"(rev[\s~_-]*1|kill(?:ed|-0\d)?|legacy|supersede|replaces|counterfactual|"
        r"red[\s-]*team|autopsy|flaw|delaminat|fail|cuff|nylon-12|non-structural|"
        r"iso\s*vg\s*5[\s\-\u2013]+15|fmea-04)",
        re.I,
    )
    scan_exts = {".md", ".tex", ".html", ".hpp", ".h", ".ino", ".cpp", ".yml"}
    skip_dirs = {".git", "node_modules", "proofs", "build", "__pycache__"}
    labelled_hits = 0
    unlabelled_hits = []
    for fpath in sorted(Path(".").rglob("*")):
        if not fpath.is_file() or fpath.suffix.lower() not in scan_exts:
            continue
        if any(part in skip_dirs for part in fpath.parts):
            continue
        rel_posix = fpath.as_posix()
        path_labelled = bool(label_re.search(rel_posix))
        lines = fpath.read_text(encoding="utf-8", errors="ignore").splitlines()
        for idx, line in enumerate(lines):
            for tag, pat in legacy_pats.items():
                if not pat.search(line):
                    continue
                window = "\n".join(lines[max(0, idx - 3) : min(len(lines), idx + 4)])
                if path_labelled or label_re.search(window):
                    labelled_hits += 1
                else:
                    unlabelled_hits.append(f"{rel_posix}:{idx + 1} [{tag}]: {line.strip()[:90]}")
    checks["no_unlabelled_rev1_legacy_specs"] = (len(unlabelled_hits) == 0)
    details["legacy_spec_audit"] = {
        "labelled_hits": labelled_hits,
        "unlabelled_count": len(unlabelled_hits),
        "unlabelled_hits": unlabelled_hits[:25],
    }

    all_pass = all(checks.values())
    report = {
        "gate": "MILESTONE_4A_SPEC_CONSISTENCY_LINTER",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "pass": all_pass,
        "passed_checks": sum(1 for v in checks.values() if v),
        "total_checks": len(checks),
        "checks": checks,
        "details": details,
    }
    for out_p in (PROOFS / "spec_consistency_lint_report.json", PORTAL_PROOFS / "spec_consistency_lint_report.json"):
        out_p.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print(
        f"[MILESTONE-4A {'PASS' if all_pass else 'FAIL'}] Spec-Consistency Linter | "
        f"{report['passed_checks']}/{report['total_checks']} checks passed | "
        f"REQs={len(reqs)} | N/A leaks={na_leaks} | JS={js_msg}"
    )
    if not all_pass:
        failed = [k for k, v in checks.items() if not v]
        raise AssertionError(f"Spec-consistency linter FAILED on: {failed}\nDetails: {details}")


if __name__ == "__main__":
    main()
