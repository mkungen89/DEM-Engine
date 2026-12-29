// SPDX-License-Identifier: BSD-3-Clause
#include "DemeParticles.h"
#include "Export.h"
#include "chrono_dem/physics/ChSystemDem.h"
#include <cstdio>
#include <stdexcept>
#include <vector>

namespace {
using namespace DemeLab;
using namespace chrono::dem;
using chrono::ChVector3f;
struct Tray {
    float x = Start, velocity = 0, time = 0, resistance = 0;
    size_t blade = 0;
    // One kg per sphere. Keep the same SI seed and plate as the portable benchmark.
    ChSystemDem sys{Radius, 3.f / (12.566370614f * Radius * Radius * Radius),
                    ChVector3f(2 * HalfX, 2 * HalfY, 3), ChVector3f(0, 0, 1.5f)};
    Tray() {
        sys.SetBDFixed(true);
        sys.SetDefragmentOnInitialize(false);
        sys.SetKn_SPH2SPH(2e5);
        sys.SetKn_SPH2WALL(2e5);
        sys.SetGn_SPH2SPH(160);
        sys.SetGn_SPH2WALL(160);
        sys.SetKt_SPH2SPH(8e4);
        sys.SetKt_SPH2WALL(8e4);
        sys.SetGt_SPH2SPH(60);
        sys.SetGt_SPH2WALL(60);
        sys.SetStaticFrictionCoeff_SPH2SPH(0.5f);
        sys.SetStaticFrictionCoeff_SPH2WALL(0.4f);
        sys.SetCohesionRatio(0);
        sys.SetAdhesionRatio_SPH2WALL(0);
        sys.SetGravitationalAcceleration(ChVector3f(0, 0, -9.81f));
        sys.SetTimeIntegrator(CHDEM_TIME_INTEGRATOR::CENTERED_DIFFERENCE);
        sys.SetFrictionMode(CHDEM_FRICTION_MODE::MULTI_STEP);
        sys.SetFixedStepSize(1.f / 14400.f);
        Grain seed[Count];
        Seed(seed);
        std::vector<ChVector3f> pos;
        for (const auto& g : seed)
            pos.emplace_back(g.x, g.y, g.z);
        sys.SetParticles(pos);
        blade = sys.CreateBCPlane(ChVector3f(Start, 0, 0), ChVector3f(1, 0, 0), true);
        sys.Initialize();
        if (sys.GetNumParticles() != Count || !sys.SetBCOffsetFunction(blade, [this](float t) {
            return double3{double(x - Start) + velocity * double(t - time), 0., 0.};
        }))
            throw std::runtime_error("Chrono DEM plane registration failed");
    }

    int Advance(Grain* output, int steps, float startX, float speed) {
        x = startX;
        velocity = speed;
        time = sys.GetSimTime();
        sys.AdvanceSimulation(steps * Dt);
        ChVector3f force;
        if (!(sys.GetSimTime() > time) || !sys.GetBCReactionForces(blade, force) || !std::isfinite(force.x()))
            return -2;
        resistance = std::fabs(force.x());
        for (int i = 0; i < Count; ++i) {
            const auto p = sys.GetParticlePosition(i);
            const auto v = sys.GetParticleVelocity(i);
            output[i] = {p.x(), p.y(), p.z(), v.x(), v.y(), v.z()};
        }
        return Valid(output) ? 0 : -3;
    }
};
}
BRIDGE_API void* DemeCreate(int abi, int count, int stride) noexcept {
    if (abi != DemeLab::Abi || count != DemeLab::Count || stride != sizeof(DemeLab::Grain))
        return nullptr;
    try { return new Tray; }
    catch (const std::exception& e) { std::fprintf(stderr, "%s\n", e.what()); }
    catch (...) {}
    return nullptr;
}
BRIDGE_API int DemeAdvance(void* handle, const DemeLab::Grain* input, DemeLab::Grain* output,
                           int steps, float blade, float speed) noexcept {
    if (!handle || !input || !output || input == output || steps < 1 || steps > DemeLab::MaxSteps ||
        !(blade >= DemeLab::Start - 0.001f && blade <= DemeLab::Stop + 0.001f && fabsf(speed) <= DemeLab::Speed + 0.001f))
        return -1;
    try { return static_cast<Tray*>(handle)->Advance(output, steps, blade, speed); }
    catch (...) { return -4; }
}
BRIDGE_API float DemeResistance(void* handle) noexcept { return handle ? static_cast<Tray*>(handle)->resistance : 0.f; }
BRIDGE_API void DemeDestroy(void* handle) noexcept { delete static_cast<Tray*>(handle); }
