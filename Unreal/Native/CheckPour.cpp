// SPDX-License-Identifier: BSD-3-Clause
#include "PourRunner.h"
#include <limits>
#include <vector>
using namespace DemePour;

int main() {
    Job j = Fixture();
    if (!j.Valid()) return 1;
    int vertices = 0, faces = 0;
    bool ok = true;
    Terrain(j, [&](float x,float y,float z){ ++vertices; ok &= x>=0 && y>=0 && z==.2f; },
        [&](int a,int b,int c){
            ++faces;
            ok &= (b%j.nx-a%j.nx)*(c/j.nx-a/j.nx) - (b/j.nx-a/j.nx)*(c%j.nx-a%j.nx) == 1;
        });
    if (!ok || vertices!=1681 || faces!=3200) return 2;
    for (int n : {1,96,223,768}) {
        j.count = n;
        Frame f;
        f.engine = Engine::ChronoHIP; f.number = 1; f.count = n;
        if (!j.Valid()) return 3;
        for (int i=0; i<n; ++i) {
            const auto a = j.Seed(i);
            f.p[i] = a;
            for (int k=0; k<i; ++k) {
                const auto b = f.p[k];
                float dx = a.x-b.x, dy = a.y-b.y, dz = a.z-b.z;
                if (dx*dx+dy*dy+dz*dz <= 4*j.Radius()*j.Radius()) return 4;
            }
        }
        if (!f.Valid(j,Engine::ChronoHIP,1) || f.Valid(j,Engine::ChronoCUDA,1) ||
            f.Valid(j,Engine::ChronoHIP,2)) return 5;
        f.finalFrame = 1;
        f.number = 18;
        if (f.Valid(j,Engine::ChronoHIP,18)) return 10; // airborne
        f.p[0].z = .2f+j.Radius();
        if (!f.Valid(j,Engine::ChronoHIP,18)) return 11;
        f.p[0].vz = -2.f;
        if (f.Valid(j,Engine::ChronoHIP,18)) return 12;
        f.number = 1; f.finalFrame = 0;
        f.p[0].z = .1f;
        if (f.Valid(j,Engine::ChronoHIP,1)) return 6;
        f.p[0].z = std::numeric_limits<float>::quiet_NaN();
        if (f.Valid(j,Engine::ChronoHIP,1)) return 7;
    }
    j.nx = Side+1;
    if (j.Valid()) return 8;
    j = Fixture(); j.heights[0] = std::numeric_limits<float>::infinity();
    if (j.Valid()) return 9;
    std::puts("PASS pour protocol, non-overlap, mesh orientation, invalid data and engine identity");
}
