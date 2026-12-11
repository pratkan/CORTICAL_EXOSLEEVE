#pragma once
#include <stdint.h>

#ifdef __CPROVER__
extern "C" float nondet_float();
#else
#include <math.h>
#endif

namespace cortical {

static inline bool is_finite_f32(float x) {
#ifdef __CPROVER__
    return !__CPROVER_isnanf(x) && !__CPROVER_isinff(x);
#else
    return isfinite(x) != 0;
#endif
}

static inline float cortical_cortical_fabsf(float v) {
#ifdef __CPROVER__
    if (__CPROVER_isnanf(v)) return v;
    return (v < 0.0f) ? -v : v;
#else
    return fabsf(v);
#endif
}

static inline float cortical_cortical_sqrtf(float v) {
#ifdef __CPROVER__
    if (__CPROVER_isnanf(v) || v <= 0.0f) return 0.0f;
    if (__CPROVER_isinff(v)) return v;
    float r = nondet_float();
    __CPROVER_assume(!__CPROVER_isnanf(r) && !__CPROVER_isinff(r));
    __CPROVER_assume(r >= 0.0f && r <= (v + 0.25f));
    return r;
#else
    return sqrtf(v);
#endif
}

// Rev 1: Pure portable C++ Teager-Kaiser Energy Operator (unhardened baseline for Rev 1 autopsy)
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
        const float psi = cortical_fabsf((x_prev1_ * x_prev1_) - (x_curr * x_prev2_));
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

// Rev 2: Formally Hardened sEMG Onset Detector (1 kHz ESP32-S3 Core 0, zero dynamic allocation)
// Driven by PhysioNet GRABMyo v1.1.0 & CBMC Formal Verification autopsies:
//   1) KILL-05 IEEE-754 non-finite (NaN/Inf) self-healing guard (prevents permanent biquad latch)
//   2) Pre-arming SENIAM contact-health interlock (flags loose/high-impedance electrodes > 8.3 uV RTI)
//   3) Two-stage lift-off blanker (50 ms >6*tau hard blank + 20 ms soft-unmute biquad priming)
//   4) 2nd-order 25 Hz Butterworth HPF (-44 dB @ 2 Hz motion drift) + 50 Hz (Q=5) mains notch (>40 dB)
//   5) Solnik amplitude-domain sqrt(EMA(|Psi|)) for crisp sub-6 ms contraction onset
class TkeoDetectorV2 {
public:
    // Max acceptable in-band resting noise (~8.3 uV RTI RMS at 990.4x gain on 3.3 V ADC)
    static inline float max_healthy_rest_rms_norm() { return 0.0050f; }

    static inline bool is_contact_healthy(float rest_rms_norm) {
        return is_finite_f32(rest_rms_norm) && (rest_rms_norm > 0.0f) && (rest_rms_norm <= max_healthy_rest_rms_norm());
    }

    struct Biquad {
        float b0, b1, b2, a1, a2;
        float z1, z2;
        Biquad() : b0(0.0f), b1(0.0f), b2(0.0f), a1(0.0f), a2(0.0f), z1(0.0f), z2(0.0f) {}
        inline void init(float b0_, float b1_, float b2_, float a1_, float a2_) {
            b0 = b0_; b1 = b1_; b2 = b2_; a1 = a1_; a2 = a2_; z1 = 0.0f; z2 = 0.0f;
        }
        inline float step(float x) {
            const float y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
        inline void reset() { z1 = 0.0f; z2 = 0.0f; }
    };

    explicit TkeoDetectorV2(float threshold = 0.025f, float alpha = 0.45f,
                            float rail_limit = 0.75f, float slew_limit = 0.42f,
                            uint16_t hard_blank_samples = 50,
                            uint16_t soft_prime_samples = 20)
        : threshold_(threshold), alpha_(alpha),
          rail_limit_(rail_limit), slew_limit_(slew_limit),
          hard_blank_samples_(hard_blank_samples),
          soft_prime_samples_(soft_prime_samples),
          hpf_(), notch_() {
        hpf_.init(0.89485864f, -1.78971728f, 0.89485864f, -1.77863178f, 0.80080265f);
        notch_.init(0.97002459f, -1.84509641f, 0.97002459f, -1.84509641f, 0.94004918f);
        reset();
    }

    bool update(float x_raw, float& out_amp_env) {
        // 0. KILL-05 Formal Guard: reject NaN/Inf before touching prev_raw_ or biquad states
        if (!is_finite_f32(x_raw)) {
            prev_raw_ = 0.0f;
            has_prev_raw_ = false;
            hard_blank_cd_ = hard_blank_samples_;
            soft_prime_cd_ = soft_prime_samples_;
            hpf_.reset();
            notch_.reset();
            x_prev2_ = 0.0f;
            x_prev1_ = 0.0f;
            envelope_ = 0.0f;
            primed_ = 0;
            out_amp_env = 0.0f;
            return false;
        }

        const float dx = has_prev_raw_ ? cortical_fabsf(x_raw - prev_raw_) : 0.0f;
        prev_raw_ = x_raw;
        has_prev_raw_ = true;

        // 1. Pre-filter rail & slew-rate lift-off detector
        if (cortical_fabsf(x_raw) >= rail_limit_ || dx >= slew_limit_) {
            hard_blank_cd_ = hard_blank_samples_;
            soft_prime_cd_ = soft_prime_samples_;
            hpf_.reset();
            notch_.reset();
            x_prev2_ = 0.0f;
            x_prev1_ = 0.0f;
            envelope_ = 0.0f;
            primed_ = 0;
            out_amp_env = 0.0f;
            return false;
        }

        // Stage A: Hard blank past >6*tau of analog 19.4 Hz coupling capacitor
        if (hard_blank_cd_ > 0) {
            hard_blank_cd_--;
            hpf_.reset();
            notch_.reset();
            x_prev2_ = 0.0f;
            x_prev1_ = 0.0f;
            envelope_ = 0.0f;
            primed_ = 0;
            out_amp_env = 0.0f;
            return false;
        }

        // 2. 25 Hz Butterworth HPF -> 50 Hz Mains Notch
        const float x_hp = hpf_.step(x_raw);
        const float x_cond = notch_.step(x_hp);

        // Stage B: Soft-unmute priming (settle biquad states on live stream while TKEO stays muted)
        if (soft_prime_cd_ > 0) {
            soft_prime_cd_--;
            x_prev2_ = x_prev1_;
            x_prev1_ = x_cond;
            if (primed_ < 2) primed_++;
            envelope_ = 0.0f;
            out_amp_env = 0.0f;
            return false;
        }

        if (primed_ < 2) {
            x_prev2_ = x_prev1_;
            x_prev1_ = x_cond;
            primed_++;
            out_amp_env = 0.0f;
            return false;
        }

        // 3. TKEO + EMA + Solnik sqrt amplitude mapping
        const float psi = cortical_fabsf((x_prev1_ * x_prev1_) - (x_cond * x_prev2_));
        envelope_ = alpha_ * psi + (1.0f - alpha_) * envelope_;
        x_prev2_ = x_prev1_;
        x_prev1_ = x_cond;

        const float amp = cortical_sqrtf(envelope_ > 0.0f ? envelope_ : 0.0f);
        out_amp_env = amp;
        return amp >= threshold_;
    }

    inline bool is_blanking() const {
        return (hard_blank_cd_ > 0) || (soft_prime_cd_ > 0);
    }

    inline bool is_hard_blanking() const {
        return hard_blank_cd_ > 0;
    }

    void reset() {
        hpf_.reset();
        notch_.reset();
        prev_raw_ = 0.0f;
        has_prev_raw_ = false;
        hard_blank_cd_ = 0;
        soft_prime_cd_ = 0;
        x_prev2_ = 0.0f;
        x_prev1_ = 0.0f;
        envelope_ = 0.0f;
        primed_ = 0;
    }

private:
    float threshold_;
    float alpha_;
    float rail_limit_;
    float slew_limit_;
    uint16_t hard_blank_samples_;
    uint16_t soft_prime_samples_;
    Biquad hpf_;
    Biquad notch_;
    float prev_raw_;
    bool has_prev_raw_;
    uint16_t hard_blank_cd_;
    uint16_t soft_prime_cd_;
    float x_prev2_;
    float x_prev1_;
    float envelope_;
    uint8_t primed_;
};

} // namespace cortical
