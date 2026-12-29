// SPDX-License-Identifier: BSD-3-Clause
// Optional native DEM-Engine integration. Keep the solver, CUDA headers and exceptions inside this library.
#include <DEM/API.h>
#include "../DEMLab/Plugins/DEMEBridge/Source/DEMEBridge/Private/DemeParticles.h"

#include <cstdio>
#include <memory>
#include <vector>

#if defined(_WIN32)
    #define DEME_EXPORT extern "C" __declspec(dllexport)
#else
    #define DEME_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {
using namespace DemeLab;

// Each instance owns a persistent solver. Initial coordinates match the CPU seed, in metres.
// The blade is a prescribed analytical plane. Its velocity is held for one UE batch at a time.
struct LiveTray {
    deme::DEMSolver solver;
    std::shared_ptr<deme::DEMTracker> tracker;

    std::vector<float3> forces, torques;
    float resistance = 0.f;

    LiveTray() {
        solver.UseFrictionlessHertzianModel();
        auto material = solver.LoadMaterial({{"E", 6.37e5f}, {"nu", 0.3f}, {"CoR", 0.3f}});
        auto sphere = solver.LoadSphereType(1.f, Radius, material);
        Grain seed[Count];
        Seed(seed);
        std::vector<float3> positions;
        for (const auto& g : seed)
            positions.push_back(make_float3(g.x, g.y, g.z));
        solver.AddClumps(sphere, positions);
        auto blade = solver.AddBCPlane(make_float3(Start, 0.f, 0.f), make_float3(1.f, 0.f, 0.f), material);
        blade->SetFamily(10);
        solver.SetFamilyPrescribedLinVel(10);
        solver.SetFamilyPrescribedAngVel(10);
        tracker = solver.Track(blade);
        solver.InstructBoxDomainDimension({-HalfX, HalfX}, {-HalfY, HalfY}, {0.f, 3.f});
        solver.InstructBoxDomainBoundingBC("top_open", material);
        solver.SetGravitationalAcceleration(make_float3(0.f, 0.f, -9.81f));
        solver.SetTimeStepSize(1.0 / 14400.0);
        solver.Initialize();
    }

    // Only read bulk state at a synchronized boundary. Clumps precede analytical owners in DEM-Engine.
    int Step(Grain* output, int steps, float x, float speed) {
        tracker->SetPos(make_float3(x, 0.f, 0.f));
        tracker->SetVel(make_float3(speed, 0.f, 0.f));
        solver.RequestContactUpdate();
        solver.DoDynamicsThenSync(steps / 480.0);
        // The plane normal is +X. Its last synchronized reaction is opposite to the push.
        tracker->ContactWrenches(forces, torques);
        if (forces.size() != 1 || !std::isfinite(forces[0].x))
            return -5;
        resistance = fmaxf(0.f, -forces[0].x);
        const auto p = solver.GetClumpPositionsHandover();
        const auto v = solver.GetOwnerVelocity(0, Count);
        if (p.size() != Count || v.size() != Count)
            return -2;
        for (int i = 0; i < Count; ++i)
            output[i] = {p[i].x, p[i].y, p[i].z, v[i].x, v[i].y, v[i].z};
        return Valid(output) ? 0 : -3;
    }
};
}  // namespace

// The consumer never creates a solver until it explicitly selects the full CUDA backend.
DEME_EXPORT void* DemeCreate(int abi, int count, int stride) noexcept {
    if (abi != DemeLab::Abi || count != DemeLab::Count || stride != sizeof(DemeLab::Grain))
        return nullptr;
    try {
        return new LiveTray;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "DEMSolver init: %s\n", e.what());
    } catch (...) {
        std::fprintf(stderr, "DEMSolver init failed\n");
    }
    return nullptr;
}

// The native solver is stateful. UE retains the input snapshot solely for CPU recovery.
DEME_EXPORT int DemeAdvance(void* handle, const DemeLab::Grain* input, DemeLab::Grain* output, int steps, float blade,
                            float speed) noexcept {
    if (!handle || !input || !output || input == output || steps < 1 || steps > DemeLab::MaxSteps ||
        !(blade >= DemeLab::Start - 0.001f && blade <= DemeLab::Stop + 0.001f && fabsf(speed) <= DemeLab::Speed + 0.001f))
        return -1;
    try {
        return static_cast<LiveTray*>(handle)->Step(output, steps, blade, speed);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "DEMSolver step: %s\n", e.what());
    } catch (...) {
        std::fprintf(stderr, "DEMSolver step failed\n");
    }
    return -4;
}

DEME_EXPORT float DemeResistance(void* handle) noexcept {
    return handle ? static_cast<LiveTray*>(handle)->resistance : 0.f;
}

DEME_EXPORT void DemeDestroy(void* handle) noexcept {
    delete static_cast<LiveTray*>(handle);
}
