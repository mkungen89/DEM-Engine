// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "../DEMLab/Plugins/DEMEBridge/Source/DEMEBridge/Public/DemePour.h"
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <string>

namespace DemePour {
template<class Vertex, class Triangle>
void Terrain(const Job& job, Vertex vertex, Triangle triangle) {
    for (int y=0; y<job.ny; ++y) for (int x=0; x<job.nx; ++x) {
        const int a = y*job.nx+x;
        vertex(x*job.pitch, y*job.pitch, job.heights[a]);
        if (x && y) {
            triangle(a-job.nx-1, a-job.nx, a);
            triangle(a-job.nx-1, a, a-1);
        }
    }
}

inline Job Fixture() {
    Job j;
    j.nx = j.ny = 41;
    j.x = j.y = 1;
    j.z = .85f;
    j.kg = .44f;
    j.count = 96;
    j.pitch = .05f;
    for (float& h : j.heights) h = .2f;
    return j;
}

inline bool Publish(const Frame& f) {
    const std::string name = std::to_string(f.number)+".frame";
    std::ofstream out("next.tmp", std::ios::binary);
    out.write(reinterpret_cast<const char*>(&f),sizeof(f));
    out.close();
    return out.good() && std::rename("next.tmp",name.c_str()) == 0;
}

template<class Simulation>
int Run(int argc, char** argv, Engine engine) {
    try {
        const bool test = argc == 2 && !std::strcmp(argv[1],"--check");
        Job job;
        if (test) job = Fixture();
        else {
            if (argc != 1) return 1;
            std::ifstream in("pour.bin",std::ios::binary);
            if (!in.read(reinterpret_cast<char*>(&job),sizeof(job)) || in.peek()!=EOF) return 2;
        }
        if (!job.Valid()) return 3;
        Simulation solver(job);
        Frame f;
        f.engine = engine;
        f.count = job.count;
        int quiet = 0;
        bool fell = false;
        for (int n=1; n<=Frames; ++n) {
            f.number = n;
            if (!solver.Step(f) || !f.Valid(job,engine,n)) return 4;
            double v2 = 0;
            float peak = 0, lowest = 100;
            for (int i=0; i<f.count; ++i) {
                const auto& p = f.p[i];
                const float speed2 = p.vx*p.vx + p.vy*p.vy + p.vz*p.vz;
                v2 += speed2;
                if (speed2 > peak) peak = speed2;
                const float gap = p.z - job.Surface(p.x,p.y);
                if (gap < lowest) lowest = gap;
                if (p.vz < -.4f) fell = true;
            }
            const bool impact = lowest <= 1.6f * job.Radius();
            const double rms = std::sqrt(v2/f.count);
            quiet = impact && rms < .13 && peak < .65f ? quiet+1 : 0;
            f.finalFrame = n >= 18 && (quiet >= 5 || (n == Frames && impact && rms < .32 && peak < 1.5f));
            if (!test && !Publish(f)) return 5;
            if (f.finalFrame) {
                if (test && (!fell || lowest < .35f*job.Radius() || lowest > 1.6f*job.Radius())) return 6;
                std::printf("PASS DEM pour engine=%d n=%d frames=%d rms=%.4f\n",int(engine),f.count,n,rms);
                return 0;
            }
        }
        return 7;
    } catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); }
    catch (...) {}
    return 8;
}
}
