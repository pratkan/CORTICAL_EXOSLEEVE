#include "../../firmware/core/tkeo.hpp"

static cortical::TkeoDetector g_v1;
static cortical::TkeoDetectorV2 g_v2;

extern "C" uint32_t cortical_static_step(float x, float* out_v1, float* out_v2) {
    float e1 = 0.0f, e2 = 0.0f;
    bool t1 = g_v1.update(x, e1);
    bool t2 = g_v2.update(x, e2);
    *out_v1 = e1;
    *out_v2 = e2;
    return (t1 ? 1u : 0u) | (t2 ? 2u : 0u);
}

extern "C" uint32_t cortical_sizeof_v2() {
    return static_cast<uint32_t>(sizeof(cortical::TkeoDetectorV2));
}
