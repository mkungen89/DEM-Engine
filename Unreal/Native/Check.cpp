// SPDX-License-Identifier: BSD-3-Clause
#include "DemePlayback.h"
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

using namespace DemeLab;
static void Require(bool ok, const char* message) {
    if (!ok) {
        std::fprintf(stderr, "FAILED: %s\n", message);
        std::exit(1);
    }
}

// Exercise the ABI with a real device when built alongside one of the GPU libraries.
#ifdef DEME_CHECK_GPU
#if defined(_WIN32)
    #define NOMINMAX
    #define WIN32_LEAN_AND_MEAN
    #include <windows.h>
#else
    #include <dlfcn.h>
#endif

// Load the exact library that will be installed. An isolated kernel build cannot catch missing DLL exports.
static void CheckDevice(const Grain* initial, const char* path) {
#if defined(_WIN32)
    HMODULE library = LoadLibraryA(path);
    auto symbol = [library](const char* name) {
        return reinterpret_cast<void*>(GetProcAddress(library, name));
    };
#else
    void* library = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    auto symbol = [library](const char* name) { return dlsym(library, name); };
#endif
    Require(library != nullptr, "library or runtime dependency missing");
    const auto DemeCreate = reinterpret_cast<CreateFn>(symbol("DemeCreate"));
    const auto DemeAdvance = reinterpret_cast<AdvanceFn>(symbol("DemeAdvance"));
    const auto DemeDestroy = reinterpret_cast<DestroyFn>(symbol("DemeDestroy"));
    const auto Reaction = reinterpret_cast<ResistanceFn>(symbol("DemeResistance"));
    Require(Reaction && DemeCreate && DemeAdvance && DemeDestroy, "missing exports");
    Require(!DemeCreate(Abi + 1, Count, sizeof(Grain)), "wrong ABI accepted");
    void* ctx = DemeCreate(Abi, Count, sizeof(Grain));
    Require(ctx != nullptr, "GPU unavailable or allocation failed");
    Grain expected[Count], result[Count]{};
    Require(DemeAdvance(ctx, initial, result, 0, Start, 0.f) != 0, "accepted zero substeps");
    for (int steps : {1, 8, 15}) {
        AdvanceCpu(initial, expected, steps, Start, Speed);
        Require(DemeAdvance(ctx, initial, result, steps, Start, Speed) == 0, "GPU step failed");
        Require(Valid(result), "invalid GPU data");
        for (int i = 0; i < Count; ++i) {
            const Grain a = result[i], b = expected[i];
            Require(fabsf(a.x - b.x) + fabsf(a.y - b.y) + fabsf(a.z - b.z) < 0.0002f, "GPU position");
            Require(fabsf(a.vx - b.vx) + fabsf(a.vy - b.vy) + fabsf(a.vz - b.vz) < 0.01f, "GPU velocity");
        }
    }
    Grain face[Count];
    Seed(face);
    face[0].x = Start + Radius;
    const float ref = AdvanceCpu(face, expected, 1, Start, Speed);
    Require(DemeAdvance(ctx, face, result, 1, Start, Speed) == 0, "wall step");
    Require(ref > 0.f && fabsf(Reaction(ctx) - ref) < 0.01f, "GPU reaction");
    Require(DemeAdvance(ctx, initial, result, 1, Start, 0.f) == 0 && Reaction(ctx) == 0.f, "stale reaction");
    DemeDestroy(ctx);
#if defined(_WIN32)
    FreeLibrary(library);
#else
    dlclose(library);
#endif
    std::puts("PASS: GPU vs CPU");
}
#endif

int main(int argc, char** argv) {
    Grain a[Count], b[Count], baseline[Count];
    Seed(a);
    Require(Valid(a), "seed");
    Require(AdvanceCpu(a, baseline, 1, Start, 0.f) == 0.f, "reaction without contact");
    a[0].x = Start + Radius;
    const float reaction = AdvanceCpu(a, b, 1, Start, Speed);
    Require(fabsf(reaction * Dt - Speed) < 1.e-5f, "unit grain momentum");
    Seed(a);
    Require(baseline[0].vz < 0.f && baseline[0].z < a[0].z, "gravity");
    Require(NormalForce(2.f * Radius, -1.f) == 0.f && NormalForce(0.10f, 0.f) > 0.f, "normal force");
    a[1] = a[0];
    AdvanceCpu(a, b, 1, Start, 0.f);
    Require(Valid(b) && b[0].vx < 0.f && b[0].vx == -b[1].vx, "coincident contact");
    Seed(a);
    a[1].x = a[0].x + 0.12f;
#ifdef DEME_CHECK_GPU
    Require(argc == 2, "GPU test expects a shared library path");
    CheckDevice(a, argv[1]);
#else
    (void)argc;
    (void)argv;
#endif
    // Identical inputs with different batch sizes must advance by the same number of fixed steps.
    AdvanceCpu(a, baseline, 16, Start, 0.f);
    AdvanceCpu(a, b, 8, Start, 0.f);
    AdvanceCpu(b, a, 8, Start, 0.f);
    Require(std::memcmp(a, baseline, sizeof(a)) == 0, "fixed step batching");
    Seed(a);
    float x = Start;
    float peak = 0.f;
    for (int frame = 0; frame < 480; ++frame) {
        const float v = frame < 45 || frame >= 245 ? 0.f : Speed;
        AdvanceCpu(a, b, 8, x, v);
        x += v * (8.f * Dt);
        Require(Valid(b), "unstable simulation");
        for (const auto& p : b) {
            Require(p.x >= x + Radius - 1.e-5f && p.x <= HalfX - Radius + 1.e-5f &&
                    fabsf(p.y) <= HalfY - Radius + 1.e-5f && p.z >= Radius, "escaped tray");
        }
        std::memcpy(a, b, sizeof(a));
    }
    for (const auto& p : a)
        peak = fmaxf(peak, p.z);
    Require(peak > 4.f * Radius && peak < 0.95f, "pile height");
    std::printf("PASS: %d grains, 3840 substeps, final height %.3f m\n", Count, peak + Radius);

    // Check bounds, truncation, corrupt headers and non-finite replay coordinates.
    std::vector<unsigned char> data(FileBytes, 0);
    Require(!ReadFrame(data.data(), FileBytes, 0, a), "bad magic");
    std::memcpy(data.data(), Signature, sizeof(Signature));
    Require(!ReadFrame(data.data(), FileBytes - 1, 0, a), "truncated capture");
    Require(!ReadFrame(data.data(), FileBytes, Frames, a), "out of range");
    const float sample = 0.25f;
    std::memcpy(data.data() + FileBytes - sizeof(float), &sample, sizeof(float));
    Require(ReadFrame(data.data(), FileBytes, Frames - 1, a) && a[Count - 1].z == sample, "last frame");
    const float nan = std::numeric_limits<float>::quiet_NaN();
    std::memcpy(data.data() + sizeof(Signature), &nan, sizeof(nan));
    Require(!ReadFrame(data.data(), FileBytes, 0, a), "non-finite sample");
    std::puts("PASS: capture reader");
}
