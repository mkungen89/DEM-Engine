// SPDX-License-Identifier: BSD-3-Clause
// Record a full NVIDIA DEMSolver settling run for playback without linking CUDA into Unreal.
#include <DEM/API.h>
#include "../../Unreal/DEMLab/Plugins/DEMEBridge/Source/DEMEBridge/Private/DemePlayback.h"

#include <fstream>
#include <iostream>
#include <vector>

int main(int argc, char** argv) {
    using namespace DemeLab;
    deme::DEMSolver solver;
    solver.UseFrictionlessHertzianModel();
    auto material = solver.LoadMaterial({{"E", 6.37e5f}, {"nu", 0.3f}, {"CoR", 0.3f}});
    auto sphere = solver.LoadSphereType(1.f, Radius, material);
    Grain initial[Count];
    Seed(initial);
    std::vector<float3> positions;
    for (const auto& g : initial)
        positions.push_back(make_float3(g.x, g.y, g.z + 0.45f));
    solver.AddClumps(sphere, positions);
    solver.InstructBoxDomainDimension({-HalfX, HalfX}, {-HalfY, HalfY}, {0.f, 3.f});
    solver.InstructBoxDomainBoundingBC("top_open", material);
    solver.SetGravitationalAcceleration(make_float3(0.f, 0.f, -9.81f));
    solver.SetTimeStepSize(1.0 / (Hertz * 240));
    solver.Initialize();

    // Record only completed frames in owner order. The reader rejects partial recordings.
    std::ofstream file(argc > 1 ? argv[1] : "DEME.bin", std::ios::binary);
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.write(Signature, sizeof(Signature));
    for (int i = 0; i < Frames; ++i) {
        const auto frame = solver.GetClumpPositionsHandover();
        if (frame.size() != Count)
            return 1;
        for (const auto& p : frame) {
            const float coordinates[] = {p.x, p.y, p.z};
            file.write(reinterpret_cast<const char*>(coordinates), sizeof(coordinates));
        }
        if (i + 1 < Frames)
            solver.DoDynamicsThenSync(1.0 / Hertz);
    }
    file.close();
    std::cout << "Wrote " << Frames << " frames for DEMLab.\n";
    return 0;
}
