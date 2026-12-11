#include "../../firmware/core/tkeo.hpp"
#include <stdint.h>

extern "C" {

int get_sizeof_v2() {
    return static_cast<int>(sizeof(cortical::TkeoDetectorV2));
}

int check_contact_health(float rest_rms_norm) {
    return cortical::TkeoDetectorV2::is_contact_healthy(rest_rms_norm) ? 1 : 0;
}

int run_rev1_batch(const float* input, int n, float threshold, float alpha,
                   float* out_env, uint8_t* out_trig) {
    if (!input || !out_env || !out_trig || n <= 0) return -1;
    cortical::TkeoDetector det(threshold, alpha);
    int triggers = 0;
    for (int i = 0; i < n; ++i) {
        float env = 0.0f;
        bool t = det.update(input[i], env);
        out_env[i] = env;
        out_trig[i] = t ? 1u : 0u;
        if (t) triggers++;
    }
    return triggers;
}

int run_rev2_batch(const float* input, int n, float threshold, float alpha,
                   float rail_limit, float slew_limit, int hard_blank, int soft_prime,
                   float* out_env, uint8_t* out_trig, uint8_t* out_blank) {
    if (!input || !out_env || !out_trig || !out_blank || n <= 0) return -1;
    cortical::TkeoDetectorV2 det(
        threshold, alpha, rail_limit, slew_limit,
        static_cast<uint16_t>(hard_blank > 0 ? hard_blank : 0),
        static_cast<uint16_t>(soft_prime > 0 ? soft_prime : 0)
    );
    int triggers = 0;
    for (int i = 0; i < n; ++i) {
        float env = 0.0f;
        bool t = det.update(input[i], env);
        out_env[i] = env;
        out_trig[i] = t ? 1u : 0u;
        out_blank[i] = det.is_blanking() ? 1u : 0u;
        if (t) triggers++;
    }
    return triggers;
}

} // extern "C"
