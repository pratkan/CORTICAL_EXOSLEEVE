#include "../../firmware/core/tkeo.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <limits>

static uint32_t xorshift32(uint32_t& s) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
}

int main() {
    constexpr int N_FUZZ = 100000;
    cortical::TkeoDetectorV2 det(0.025f, 0.45f, 0.75f, 0.42f, 50, 20);

    uint32_t rng = 0xC0771CA1u;
    int nonfinite_injected = 0;
    int nonfinite_blocked = 0;
    int rail_or_slew_events = 0;
    int max_blank_count = 0;

    const auto t0 = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < N_FUZZ; ++i) {
        uint32_t r = xorshift32(rng);
        float x = 0.0f;
        const uint32_t bucket = r % 200u;
        if (bucket == 0u) {
            x = std::numeric_limits<float>::quiet_NaN();
            nonfinite_injected++;
        } else if (bucket == 1u) {
            x = std::numeric_limits<float>::infinity();
            nonfinite_injected++;
        } else if (bucket == 2u) {
            x = -std::numeric_limits<float>::infinity();
            nonfinite_injected++;
        } else if (bucket == 3u) {
            x = 1e-40f;  // IEEE-754 subnormal
        } else if (bucket == 4u) {
            x = 1.0f;    // 0xFFF ADC rail slam
            rail_or_slew_events++;
        } else if (bucket == 5u) {
            x = -1.0f;   // 0x000 ADC rail slam
            rail_or_slew_events++;
        } else {
            // Bounded random sEMG + 50 Hz interference in [-0.35, +0.35]
            const float u = static_cast<float>(r & 0xFFFFu) / 32768.0f - 1.0f;
            x = 0.25f * u + 0.08f * sinf(2.0f * 3.14159265f * 50.0f * static_cast<float>(i) / 1000.0f);
        }

        float env = -999.0f;
        bool trig = det.update(x, env);
        if (!std::isfinite(env) || env < 0.0f) {
            std::fprintf(stderr, "FAIL: non-finite or negative output at sample %d (env=%f)\n", i, env);
            return 1;
        }
        if (!std::isfinite(x)) {
            if (trig || env != 0.0f || !det.is_blanking()) {
                std::fprintf(stderr, "FAIL: non-finite input not safely blanked at sample %d\n", i);
                return 2;
            }
            nonfinite_blocked++;
        }
        if (det.is_blanking()) max_blank_count++;
    }
    const auto t1 = std::chrono::high_resolution_clock::now();
    const double elapsed_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
    const double ns_per_sample = (elapsed_us * 1000.0) / static_cast<double>(N_FUZZ);

    // KILL-05 Explicit Self-Healing Proof: inject NaN mid-stream, wait 80 ms, then inject ballistic burst
    det.reset();
    float env = 0.0f;
    for (int i = 0; i < 100; ++i) det.update(0.002f * sinf(0.5f * i), env);
    // Inject lethal NaN burst (permanently bricked pre-KILL-05 detector!)
    bool nan_trig = det.update(std::numeric_limits<float>::quiet_NaN(), env);
    if (nan_trig || env != 0.0f) return 3;
    // Allow 80 ms clean recovery (> 50 ms hard + 20 ms soft prime)
    for (int i = 0; i < 80; ++i) {
        bool t = det.update(0.001f * sinf(0.4f * i), env);
        if (!std::isfinite(env) || t) return 4;
    }
    // Now fire clean 120 Hz ballistic forearm burst (0.18 amplitude) and confirm detector fires <= 10 ms!
    int burst_onset_ms = -1;
    for (int i = 0; i < 40; ++i) {
        const float sig = 0.18f * sinf(2.0f * 3.14159265f * 120.0f * static_cast<float>(i) / 1000.0f);
        if (det.update(sig, env) && burst_onset_ms < 0) {
            burst_onset_ms = i;
        }
        if (!std::isfinite(env)) return 5;
    }
    if (burst_onset_ms < 0 || burst_onset_ms > 10) {
        std::fprintf(stderr, "FAIL: post-NaN self-healing burst failed (onset=%d ms)\n", burst_onset_ms);
        return 6;
    }

    // Rev 1 contrast check: verify unhardened Rev 1 DOES poison on NaN (honest negative proof)
    cortical::TkeoDetector rev1(0.025f, 0.25f);
    float e1 = 0.0f;
    rev1.update(0.01f, e1);
    rev1.update(0.02f, e1);
    rev1.update(std::numeric_limits<float>::quiet_NaN(), e1);
    rev1.update(0.01f, e1);
    const bool rev1_poisoned_by_nan = std::isnan(e1);

    std::printf(
        "{\"samples\":%d,\"nonfinite_injected\":%d,\"nonfinite_blocked\":%d,"
        "\"rail_events\":%d,\"blanked_samples\":%d,\"post_nan_recovery_ms\":%d,"
        "\"rev1_poisoned_by_nan\":%s,\"sizeof_v2_bytes\":%u,\"host_ns_per_sample\":%.2f}\n",
        N_FUZZ, nonfinite_injected, nonfinite_blocked, rail_or_slew_events,
        max_blank_count, burst_onset_ms, rev1_poisoned_by_nan ? "true" : "false",
        static_cast<unsigned>(sizeof(cortical::TkeoDetectorV2)), ns_per_sample
    );
    return 0;
}
