// SPDX-License-Identifier: BSD-3-Clause
#include "DemeParticles.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <vector>
#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <dlfcn.h>
#endif

using namespace DemeLab;
using Clock = std::chrono::steady_clock;
static double Milliseconds(Clock::time_point t) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}

// Identical prescribed path, without feedback. Never report a CPU fallback as GPU data.
int main(int argc, char** argv) {
    if (argc > 2) return 1;
    Grain a[Count], b[Count]{};
    Seed(a);
    void* context = nullptr;
    AdvanceFn step = nullptr;
    ResistanceFn load = nullptr;
    DestroyFn release = nullptr;
    const auto start = Clock::now();
    if (argc == 2) {
#ifdef _WIN32
        auto lib = LoadLibraryExA(argv[1], nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
        auto symbol = [lib](const char* name) { return GetProcAddress(lib, name); };
#else
        auto lib = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
        auto symbol = [lib](const char* name) { return dlsym(lib, name); };
#endif
        if (!lib) { std::fprintf(stderr, "Library or dependency missing\n"); return 2; }
        auto create = reinterpret_cast<CreateFn>(symbol("DemeCreate"));
        step = reinterpret_cast<AdvanceFn>(symbol("DemeAdvance"));
        load = reinterpret_cast<ResistanceFn>(symbol("DemeResistance"));
        release = reinterpret_cast<DestroyFn>(symbol("DemeDestroy"));
        if (!create || !step || !load || !release || !(context = create(Abi, Count, sizeof(Grain)))) {
            std::fprintf(stderr, "Backend initialization failed\n");
            return 3;
        }
    }
    const double init = Milliseconds(start);
    float x = Start, peak = 0, highest = 0;
    std::vector<double> elapsed;
    for (int frame = 0; frame < 480; ++frame) {
        const float v = frame < 45 || frame >= 245 ? 0.f : Speed;
        const auto before = Clock::now();
        const int error = context ? step(context, a, b, 8, x, v) : 0;
        const float force = context ? load(context) : AdvanceCpu(a, b, 8, x, v);
        elapsed.push_back(Milliseconds(before));
        if (error || !Valid(b) || !std::isfinite(force) || force < 0.f) {
            if (context) release(context);
            std::fprintf(stderr, "Invalid frame %d, status %d\n", frame, error);
            return 4;
        }
        peak = std::max(peak, force);
        x += v * (8.f * Dt);
        std::memcpy(a, b, sizeof(a));
    }
    if (context) release(context);
    for (auto& grain : a) highest = std::max(highest, grain.z + Radius);
    std::sort(elapsed.begin(), elapsed.end());
    std::printf("%s  n=%d init_ms=%.2f p50_ms=%.3f p95_ms=%.3f height_m=%.4f peak_sample_N=%.2f\n",
                argc == 2 ? argv[1] : "CPU", Count, init, elapsed[239], elapsed[455], highest, peak);
    return peak > 0 && highest > 2 * Radius ? 0 : 5;
}
