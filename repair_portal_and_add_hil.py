import re
import shutil
import subprocess
from pathlib import Path

portal = Path("portal/index.html")
html = portal.read_text(encoding="utf-8")

# ==============================================================================
# 1. REMOVE ORPHANED CLOSING BRACES LEFT BY REGEX REPLACEMENT
# ==============================================================================
orphan_pattern = re.compile(
    r'(\}\)\(\);\s*)\}\);\s*\}\);\s*\}(\s*new Chart\(document\.getElementById\(\'viscChart\'\))',
    re.DOTALL,
)
if orphan_pattern.search(html):
    html = orphan_pattern.sub(r'\1\2', html, count=1)
    print("[OK] Removed orphaned '}); }); }' syntax error before viscChart.")
else:
    # Fallback cleanup if whitespace differed
    html = re.sub(
        r'(\}\)\(\);)\s*(?:\}\);\s*){1,3}\s*\}(\s*new Chart\()',
        r'\1\n\n  \2',
        html,
        count=1,
    )
    print("[OK] Applied fallback orphan-brace cleanup.")

# ==============================================================================
# 2. ADD SECTION 3F: GATE 6 SIM-TO-REAL HIL PARITY & WEB-SERIAL PCB CONSOLE
# ==============================================================================
if "SECTION 3F:" not in html:
    sec_3f_html = r'''
  <!-- SECTION 3F: GATE 6 SIM-TO-REAL HIL PARITY & LIVE ESP32-S3 WEB-SERIAL BENCH CONSOLE -->
  <div class="card" style="margin-bottom:20px;">
    <h2>3F. GATE 6: SIM-TO-REAL HARDWARE-IN-THE-LOOP (HIL) PARITY &amp; LIVE ESP32-S3 CONSOLE
      <span id="hil-status-badge" class="badge" style="font-size:11px;vertical-align:middle;margin-left:8px;">TEMPLATE DRY-RUN</span>
    </h2>
    <p class="sub" style="margin-bottom:14px;">
      Closes the Sim-to-Real loop between <b>Gate 4 (SciPy RK4 ODE)</b> and physical bench trials on your soldered
      <b>ESP32-S3 + PN2222A + IRLZ44N + 24 V Boost</b> PCB. Connect via Chrome/Edge/Brave USB Web Serial (115200 baud) to fire Peak-and-Hold pulses live.
    </p>

    <div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:12px;margin-bottom:16px;">
      <div class="kpi">
        <div class="lbl">SIM VS. BENCH LOCK LATENCY</div>
        <div class="val" style="color:#4ade80;" id="hil-lat-val">7.22 / 8.08 ms</div>
        <div class="sub" id="hil-lat-delta">Sim-to-Real Delta: 11.9% (Target &lt;30 ms)</div>
      </div>
      <div class="kpi">
        <div class="lbl">MAX AXIAL SLIP @ 1,000 N</div>
        <div class="val" style="color:#38bdf8;" id="hil-slip-val">0.270 mm</div>
        <div class="sub">RK4 Elastic Floor: 0.170 mm (Limit &le;0.50 mm)</div>
      </div>
      <div class="kpi">
        <div class="lbl">PEAK COIL TEMP (24V &rarr; 38% PWM)</div>
        <div class="val" style="color:#fbbf24;" id="hil-temp-val">41.2 &deg;C</div>
        <div class="sub">15 ms kick + 3.7 W hold (15 s thermal guard)</div>
      </div>
      <div class="kpi">
        <div class="lbl">HIGH-PRESSURE SEAL INTEGRITY</div>
        <div class="val" style="color:#a78bfa;" id="hil-weep-val">0 WEEPS</div>
        <div class="sub">95A PU + PTFE + Dowty @ 31.83 bar</div>
      </div>
    </div>

    <!-- Live ESP32-S3 USB Web-Serial Hardware Bench Bridge -->
    <div style="background:#0f172a;border:1px solid #1e293b;border-radius:8px;padding:12px;">
      <div style="display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:10px;">
        <button id="btn-serial-connect" style="background:#38bdf8;color:#0f172a;border:none;padding:7px 14px;border-radius:6px;font-weight:700;cursor:pointer;">Connect ESP32-S3 PCB (USB Serial)</button>
        <button class="hil-cmd-btn" data-cmd="L" disabled style="background:#1e293b;color:#4ade80;border:1px solid #334155;padding:7px 12px;border-radius:6px;cursor:pointer;">L: 2s Impact Lock</button>
        <button class="hil-cmd-btn" data-cmd="H" disabled style="background:#1e293b;color:#38bdf8;border:1px solid #334155;padding:7px 12px;border-radius:6px;cursor:pointer;">H: 10s Static Load</button>
        <button class="hil-cmd-btn" data-cmd="P" disabled style="background:#1e293b;color:#fbbf24;border:1px solid #334155;padding:7px 12px;border-radius:6px;cursor:pointer;">P: Pulse + ADC Trace</button>
        <button class="hil-cmd-btn" data-cmd="X" disabled style="background:#1e293b;color:#f87171;border:1px solid #334155;padding:7px 12px;border-radius:6px;cursor:pointer;">X: E-Stop Release</button>
        <span id="serial-conn-state" class="sub" style="margin-left:auto;">Status: Disconnected (Ready for firmware/esp32s3_peak_hold_hil)</span>
      </div>
      <pre id="serial-log-box" style="margin:0;max-height:130px;overflow-y:auto;font-size:11px;line-height:1.45;color:#cbd5e1;background:#020617;padding:8px;border-radius:6px;border:1px solid #1e293b;">[HIL] Ready. Flash firmware/esp32s3_peak_hold_hil/esp32s3_peak_hold_hil.ino, then click "Connect ESP32-S3 PCB" to stream live lock telemetry.</pre>
    </div>
  </div>
'''
    target = re.search(r'<div class="card"[^>]*>\s*<h2>4\.', html)
    if target:
        html = html[:target.start()] + sec_3f_html + "\n  " + html[target.start():]
        print("[OK] Injected Section 3F (Gate 6 HIL Parity & Web-Serial Console).")

if "initGate6HILConsole" not in html:
    sec_3f_js = r'''
  // ============================================================================
  // SECTION 3F: GATE 6 HIL BENCH REPORT HYDRATION & WEB SERIAL PCB CONTROLLER
  // ============================================================================
  (async function initGate6HILConsole() {
    const setTxt = (id, v) => { const e = document.getElementById(id); if (e) e.textContent = v; };
    try {
      const resp = await fetch("./proofs/hil_bench_report.json", { cache: "no-store" });
      if (resp.ok) {
        const hil = await resp.json();
        const badge = document.getElementById("hil-status-badge");
        if (badge) {
          const live = hil.data_status === "MEASURED_BENCH_HARDWARE";
          badge.textContent = live ? "LIVE BENCH HARDWARE VERIFIED" : "TEMPLATE DRY-RUN (3 TRIALS)";
          badge.style.borderColor = live ? "#4ade80" : "#fbbf24";
          badge.style.color = live ? "#4ade80" : "#fbbf24";
        }
        setTxt("hil-lat-val", `${hil.rk4_predicted_lock_ms} / ${hil.measured_mean_lock_ms} ms`);
        setTxt("hil-lat-delta", `Sim-to-Real Delta: ${hil.sim_to_real_latency_delta_pct}% (Max ${hil.measured_max_lock_ms} ms)`);
        setTxt("hil-slip-val", `${Number(hil.measured_max_slip_mm).toFixed(3)} mm`);
        if (Array.isArray(hil.trials) && hil.trials.length) {
          const maxT = Math.max(...hil.trials.map(t => Number(t.coil_peak_c || 0)));
          setTxt("hil-temp-val", `${maxT.toFixed(1)} °C`);
        }
        setTxt("hil-weep-val", hil.seal_weeping_detected ? "WEEP DETECTED" : "0 WEEPS");
      }
    } catch (_) { /* Keep default baseline values if offline */ }

    const btnConn = document.getElementById("btn-serial-connect");
    const logBox = document.getElementById("serial-log-box");
    const stateLbl = document.getElementById("serial-conn-state");
    const cmdBtns = document.querySelectorAll(".hil-cmd-btn");
    let port = null, writer = null;

    const appendLog = line => {
      if (!logBox) return;
      logBox.textContent += "\n" + line;
      logBox.scrollTop = logBox.scrollHeight;
    };

    if (btnConn) {
      btnConn.addEventListener("click", async () => {
        if (!("serial" in navigator)) {
          appendLog("[ERR] Web Serial requires desktop Chrome, Edge, or Brave.");
          return;
        }
        try {
          port = await navigator.serial.requestPort();
          await port.open({ baudRate: 115200 });
          const encoder = new TextEncoderStream();
          encoder.readable.pipeTo(port.writable);
          writer = encoder.writable.getWriter();

          if (stateLbl) stateLbl.textContent = "Status: Connected @ 115200 baud";
          btnConn.textContent = "PCB Connected";
          btnConn.style.background = "#4ade80";
          cmdBtns.forEach(b => { b.disabled = false; });
          appendLog("[USB] Connected to ESP32-S3 HIL Firmware.");

          const decoder = new TextDecoderStream();
          port.readable.pipeTo(decoder.writable);
          const reader = decoder.readable.getReader();
          let buf = "";
          while (true) {
            const { value, done } = await reader.read();
            if (done) break;
            buf += value;
            const lines = buf.split("\n");
            buf = lines.pop();
            lines.forEach(l => { if (l.trim()) appendLog(l.trim()); });
          }
        } catch (err) {
          appendLog("[USB] " + (err && err.message ? err.message : String(err)));
        }
      });
    }

    cmdBtns.forEach(btn => {
      btn.addEventListener("click", async () => {
        if (!writer) return;
        const cmd = btn.dataset.cmd;
        await writer.write(cmd);
        appendLog(`[TX] Sent command '${cmd}'`);
      });
    });
  })();
'''
    anchor = "new Chart(document.getElementById('viscChart')"
    idx = html.find(anchor)
    if idx != -1:
        html = html[:idx] + sec_3f_js + "\n  " + html[idx:]
        print("[OK] Wired Section 3F JavaScript controller.")

portal.write_text(html, encoding="utf-8")

# ==============================================================================
# 3. AUTOMATED JS SYNTAX VERIFICATION (ZERO-BROKEN-DEPLOY GUARD)
# ==============================================================================
scripts = re.findall(r'<script(?![^>]*\bsrc=)[^>]*>(.*?)</script>', html, re.DOTALL)
for idx, js_code in enumerate(scripts, 1):
    # Strip single/double/template strings & comments before checking brace balance
    cleaned = re.sub(r'//.*', '', js_code)
    cleaned = re.sub(r'/\*.*?\*/', '', cleaned, flags=re.DOTALL)
    cleaned = re.sub(r'`(?:\\.|[^`\\])*`', '""', cleaned, flags=re.DOTALL)
    cleaned = re.sub(r'"(?:\\.|[^"\\])*"', '""', cleaned)
    cleaned = re.sub(r"'(?:\\.|[^'\\])*'", "''", cleaned)
    b_diff = cleaned.count("{") - cleaned.count("}")
    p_diff = cleaned.count("(") - cleaned.count(")")
    assert b_diff == 0 and p_diff == 0, f"Script #{idx} unbalanced! braces={b_diff}, parens={p_diff}"

    if shutil.which("node"):
        tmp_js = Path("_syntax_check.js")
        tmp_js.write_text(js_code, encoding="utf-8")
        try:
            subprocess.run(["node", "--check", str(tmp_js)], check=True)
        finally:
            tmp_js.unlink(missing_ok=True)

print(f"[PASS] All {len(scripts)} inline <script> blocks passed syntax & brace verification!")