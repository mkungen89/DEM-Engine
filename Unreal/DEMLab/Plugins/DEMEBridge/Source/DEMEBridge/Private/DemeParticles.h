// Copyright (c) 2021, SBEL GPU Development Team and University of Wisconsin - Madison
// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <cmath>
#include <cstdint>

// A small equal-sphere specialization of DEM-Engine for the UE test bed.
// See src/kernel/DEMHelperKernels.cuh and DEMCustomizablePolicies/FrictionlessHertzianForceModel.cu.
// SI units throughout. Only the UE presentation layer converts metres to centimetres.
#if defined(__CUDACC__) || defined(__HIPCC__)
    #define DEME_HD __host__ __device__
#else
    #define DEME_HD
#endif

namespace DemeLab {
constexpr int Count = 12 * 8 * 3;
constexpr float Radius = 0.062f;
constexpr float HalfX = 1.45f;
constexpr float HalfY = 0.56f;
constexpr float Start = -1.26f;
constexpr float Stop = 0.40f;
constexpr float Dt = 1.f / 480.f;
constexpr int MaxSteps = 24;
constexpr float Speed = 0.48f;
constexpr int Abi = 1;

struct Grain {
    float x, y, z, vx, vy, vz;
};
static_assert(sizeof(Grain) == 24, "Unexpected ABI packing");

// Fixed memory layout across the UE module and optional GPU DLL. The caller owns both snapshots.
using CreateFn = void* (*)(int, int, int);
using AdvanceFn = int (*)(void*, const Grain*, Grain*, int, float, float);
using ResistanceFn = float (*)(void*);
using DestroyFn = void (*)(void*);

// Slight offsets between courses break vertical stacks while keeping all initial centres disjoint.
inline void Seed(Grain* grains) {
    for (int i = 0; i < Count; ++i) {
        const int row = (i / 12) % 8;
        const int layer = i / 96;
        grains[i] = {-0.885f + (i % 12) * 0.132f + (layer % 2) * 0.04f,
                     -0.472f + row * 0.132f + (layer % 2) * 0.02f,
                     0.18f + layer * 0.14f + 0.003f * ((i * 17) % 11), 0.f, 0.f, 0.f};
    }
}

// Equal sphere contact disk: area / pi = r^2 - d^2 / 4. Use unit masses,
// effective Young modulus 350 kPa and beta = -0.36. Clamp tensile force at separation.
DEME_HD inline float NormalForce(float distance, float projectedSpeed) {
    const float depth = 2.f * Radius - distance;
    if (depth <= 0.f)
        return 0.f;
    const float disk = sqrtf(fmaxf(0.f, Radius * Radius - 0.25f * distance * distance));
    const float sn = 700000.f * disk;
    const float damping = -0.72f * sqrtf((5.f / 6.f) * sn * 0.5f);
    return fmaxf(0.f, (2.f / 3.f) * sn * depth + damping * projectedSpeed);
}

// Each worker reads the same immutable snapshot and writes one result. Small, fixed O(N^2)
// reference scene, avoiding atomics and solver-wide CUDA/JIT dependencies.
DEME_HD inline Grain Integrate(const Grain* grains, int i, float blade, float speed,
                               float* impulse = nullptr) {
    Grain a = grains[i];
    float ax = 0.f, ay = 0.f, az = -9.81f;
    for (int j = 0; j < Count; ++j) {
        if (j == i)
            continue;
        const Grain b = grains[j];
        const float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
        const float d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= 4.f * Radius * Radius)
            continue;
        const float d = sqrtf(d2);
        // Coincident particles receive opposite normals, even before a direction exists.
        const float inv = d > 1.e-8f ? 1.f / d : 0.f;
        const float nx = inv > 0.f ? dx * inv : (i < j ? -1.f : 1.f);
        const float ny = dy * inv, nz = dz * inv;
        const float vn = (a.vx - b.vx) * nx + (a.vy - b.vy) * ny + (a.vz - b.vz) * nz;
        const float force = NormalForce(d, vn);
        ax += nx * force;
        ay += ny * force;
        az += nz * force;
    }
    a.vx = (a.vx + ax * Dt) * 0.999f;
    a.vy = (a.vy + ay * Dt) * 0.999f;
    a.vz = (a.vz + az * Dt) * 0.999f;
    a.x += a.vx * Dt;
    a.y += a.vy * Dt;
    a.z += a.vz * Dt;

    // Project on the open tray and moving vertical plane. Wall response is intentionally inelastic.
    if (a.x < blade + Radius) {
        a.x = blade + Radius;
        // Each grain has unit mass in kg. Only the normal impulse transmitted by the blade counts.
        if (impulse)
            *impulse += fmaxf(0.f, speed - a.vx);
        a.vx = fmaxf(a.vx, speed);
    }
    if (a.x > HalfX - Radius) {
        a.x = HalfX - Radius;
        a.vx = fminf(a.vx, 0.f);
    }
    if (fabsf(a.y) > HalfY - Radius) {
        a.y = copysignf(HalfY - Radius, a.y);
        if (a.y * a.vy > 0.f)
            a.vy = 0.f;
    }
    if (a.z < Radius) {
        a.z = Radius;
        a.vz = fmaxf(0.f, a.vz);
        a.vx *= 0.96f;
        a.vy *= 0.96f;
    }
    return a;
}

// Host reference and fallback path. Keep the input untouched if the GPU rejects a batch.
inline float AdvanceCpu(const Grain* input, Grain* output, int steps, float blade, float speed) {
    if (steps < 1 || steps > MaxSteps)
        return 0.f;
    float impulse = 0.f;
    Grain temp[Count];
    const Grain* from = input;
    for (int step = 1; step <= steps; ++step) {
        Grain* to = ((steps - step) % 2 == 0) ? output : temp;
        for (int i = 0; i < Count; ++i)
            to[i] = Integrate(from, i, blade + speed * (step * Dt), speed, &impulse);
        from = to;
    }
    return impulse / (steps * Dt);
}

inline bool Valid(const Grain* grains) {
    for (int i = 0; i < Count; ++i) {
        const Grain& a = grains[i];
        if (!(fabsf(a.x) <= HalfX && fabsf(a.y) <= HalfY && a.z >= 0.f && a.z <= 10.f &&
              fabsf(a.vx) < 100.f && fabsf(a.vy) < 100.f && fabsf(a.vz) < 100.f))
            return false;
    }
    return true;
}
}  // namespace DemeLab
#undef DEME_HD
