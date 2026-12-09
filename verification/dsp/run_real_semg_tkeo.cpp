#include "tkeo.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

// Usage: run_real_semg_tkeo <v1|v2> <alpha> <input_f32.bin> <output_f32.bin>
int main(int argc, char** argv) {
    if (argc < 5) {
        std::fprintf(stderr, "Usage: %s <v1|v2> <alpha> <in.bin> <out.bin>\n", argv[0]);
        return 2;
    }
    const bool use_v2 = (std::strcmp(argv[1], "v2") == 0);
    const float alpha = std::strtof(argv[2], nullptr);
    FILE* fin = std::fopen(argv[3], "rb");
    FILE* fout = std::fopen(argv[4], "wb");
    if (!fin || !fout) {
        std::fprintf(stderr, "Failed to open binary stream files.\n");
        return 3;
    }

    cortical::TkeoDetector det_v1(1.0f, alpha);
    cortical::TkeoDetectorV2 det_v2(1.0f, alpha);
    std::vector<float> in_buf(4096);
    std::vector<float> out_buf(4096);

    while (true) {
        const std::size_t n = std::fread(in_buf.data(), sizeof(float), in_buf.size(), fin);
        if (n == 0) break;
        for (std::size_t i = 0; i < n; ++i) {
            float env = 0.0f;
            if (use_v2) {
                det_v2.update(in_buf[i], env);
            } else {
                det_v1.update(in_buf[i], env);
            }
            out_buf[i] = env;
        }
        std::fwrite(out_buf.data(), sizeof(float), n, fout);
    }

    std::fclose(fin);
    std::fclose(fout);
    return 0;
}
