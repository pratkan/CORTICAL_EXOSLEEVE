#pragma once
#include <cmath>
#include <cstdint>

namespace cortical {

// Pure portable C++ Teager-Kaiser Energy Operator (TKEO)
// Compiles identically for ESP32-S3 Core 0 (1 kHz SAR ADC) and Browser WASM Twin
class TkeoDetector {
public:
    explicit TkeoDetector(float threshold = 0.025f, float alpha = 0.25f)
        : threshold_(threshold), alpha_(alpha),
          x_prev2_(0.0f), x_prev1_(0.0f), envelope_(0.0f), primed_(0) {}

    // Psi[x(n)] = x^2(n) - x(n+1) * x(n-1)
    bool update(float x_curr, float& out_envelope) {
        if (primed_ < 2) {
            x_prev2_ = x_prev1_;
            x_prev1_ = x_curr;
            primed_++;
            out_envelope = 0.0f;
            return false;
        }
        const float psi = std::fabs((x_prev1_ * x_prev1_) - (x_curr * x_prev2_));
        envelope_ = alpha_ * psi + (1.0f - alpha_) * envelope_;
        x_prev2_ = x_prev1_;
        x_prev1_ = x_curr;
        out_envelope = envelope_;
        return envelope_ >= threshold_;
    }

    void reset() {
        x_prev2_ = 0.0f;
        x_prev1_ = 0.0f;
        envelope_ = 0.0f;
        primed_ = 0;
    }

private:
    float threshold_;
    float alpha_;
    float x_prev2_;
    float x_prev1_;
    float envelope_;
    uint8_t primed_;
};

} // namespace cortical
