#include "tkeo.hpp"
#include <cmath>
#include <fstream>
#include <iostream>

int main() {
    constexpr int FS = 1000;          // 1 kHz ESP32-S3 SAR ADC sampling rate
    constexpr int TOTAL_MS = 200;     // 200 ms simulated window
    constexpr int BURST_START = 100;  // Sudden shock contraction at t = 100 ms
    constexpr float PI = 3.14159265359f;

    cortical::TkeoDetector detector(0.035f, 0.25f);

    int false_triggers = 0;
    int detect_ms = -1;
    float peak_env_noise = 0.0f;
    float peak_env_burst = 0.0f;

    for (int n = 0; n < TOTAL_MS; ++n) {
        const float t = static_cast<float>(n) / static_cast<float>(FS);
        // Baseline: 50 Hz Indian mains interference + minor electrode drift
        float x = 0.08f * std::sin(2.0f * PI * 50.0f * t)
                + 0.015f * std::sin(2.0f * PI * 150.0f * t);

        // High-frequency motor unit action potential burst (90-220 Hz) starting at 100 ms
        if (n >= BURST_START && n < BURST_START + 45) {
            x += 0.55f * std::sin(2.0f * PI * 145.0f * t)
               + 0.35f * std::sin(2.0f * PI * 210.0f * t);
        }

        float env = 0.0f;
        bool triggered = detector.update(x, env);

        if (n < BURST_START) {
            if (env > peak_env_noise) peak_env_noise = env;
            if (triggered) false_triggers++;
        } else {
            if (env > peak_env_burst) peak_env_burst = env;
            if (triggered && detect_ms < 0) detect_ms = n - BURST_START;
        }
    }

    const float snr_ratio = (peak_env_noise > 1e-6f) ? (peak_env_burst / peak_env_noise) : 999.0f;
    const bool pass = (false_triggers == 0) && (detect_ms >= 0) && (detect_ms <= 5) && (snr_ratio >= 8.0f);

    std::ofstream out("proofs/dsp_report.json");
    out << "{\n"
        << "  \"sample_rate_hz\": " << FS << ",\n"
        << "  \"false_triggers_under_50hz_hum\": " << false_triggers << ",\n"
        << "  \"detection_latency_ms\": " << detect_ms << ",\n"
        << "  \"tkeo_burst_to_hum_ratio\": " << snr_ratio << ",\n"
        << "  \"pass\": " << (pass ? "true" : "false") << "\n"
        << "}\n";
    out.close();

    std::cout << "TKEO DSP Test -> latency=" << detect_ms
              << "ms, false_triggers=" << false_triggers
              << ", burst/hum=" << snr_ratio
              << ", pass=" << (pass ? "PASS" : "FAIL") << std::endl;

    return pass ? 0 : 1;
}
