// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "../DEMLab/Plugins/DEMEBridge/Source/DEMEBridge/Public/DemeArmControl.h"
#include <chrono>
#include <thread>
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

// Keep the sloping cutting edges on their own rigid mesh. Their measured force
// cannot include contact on the gate, cheeks, back wall or stationary terrain.
template<class Vertex, class Triangle>
void Bucket(bool teeth, Vertex vertex, Triangle triangle) {
    int i = 0;
    auto quad = [&](Grain a, Grain b, Grain c, Grain d) {
        for (auto v : {a,b,c,d}) vertex(v.x,v.y,v.z);
        triangle(i,i+1,i+2);
        triangle(i,i+2,i+3);
        i += 4;
    };
    constexpr float front = -.27f, rear = .25f, side = .255f, h = .29f;
    if (teeth) {
        for (int k=0; k<Teeth; ++k) {
            const float lo = ToothY(k)-ToothWidth/2, hi = lo+ToothWidth;
            const float tip = front-ToothLength;
            quad({tip,lo,-.026f}, {front,lo,0}, {front,hi,0}, {tip,hi,-.026f});
        }
        return;
    }
    quad({front,-side,0},{rear,-side,0},{rear,side,0},{front,side,0});
    quad({rear,side,0},{rear,-side,0},{rear,-side,h},{rear,side,h});
    quad({rear,-side,0},{front,-side,0},{front,-side,h},{rear,-side,h});
    quad({front,side,0},{rear,side,0},{rear,side,h},{front,side,h});
}

inline Job CutFixture() {
    Job j;
    j.stage = Stage::Dig;
    j.nx = j.ny = 49;
    j.x = j.y = 1.2f;
    j.kg = .44f;
    j.count = 147;
    j.pitch = .05f;
    return j;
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

// The game sends one atomic control record per observed frame. A pause
// therefore holds the simulation and cannot replay a stale joystick command.
inline bool ReadControl(int n, DemeArm::Input& u) {
    const auto name=std::to_string(n)+".input";
    const auto end=std::chrono::steady_clock::now()+std::chrono::minutes(5);
    while (std::chrono::steady_clock::now()<end) {
        std::ifstream in(name,std::ios::binary);
        if (in) {
            if (!in.read(reinterpret_cast<char*>(&u),sizeof(u)) || in.peek()!=EOF) return false;
            in.close();
            std::remove(name.c_str());
            return u.Valid(Version,n);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
}

// One GPU scene stays alive through cutting, transport, spillage and release.
// No positions are re-seeded. A command controls the valves, never the pose.
template<class Simulation>
int Live(const Job& j,Engine engine) {
    Simulation solver(j);
    Frame f;
    f.engine=engine;
    f.count=j.count;
    f.arm=j.arm;
    int quiet=0;
    for (int n=1;n<=DemeArm::MaxTicks;++n) {
        DemeArm::Input cmd;
        if (!ReadControl(n,cmd)) return 12;
        f.number=n;
        f.toothN=0;
        float contact=0;
        for (int i=0;i<Samples;++i) {
            DemeArm::Reaction load;
            if (!solver.Interact(f.arm.Tool(),load) || !load.Valid()) return 13;
            f.toothN=std::max(f.toothN,load.tooth);
            contact=std::max(contact,load.force.Norm());
            DemeArm::SupportedStep(f.arm,cmd,load,j);
            if (!f.arm.Valid()) return 14;
        }
        if (!solver.Step(f)) return 4;
        f.held=f.Occupancy();
        if (!f.Valid(j,engine,n)) return 4;
        // A finish request is reversible until the bucket is clear and all
        // grains have had time to come to rest on the ground or each other.
        const auto tool=f.arm.Tool();
        bool still=!f.held && n>=18 && contact<.1f && f.toothN<.1f &&
                   tool.velocity.Norm()<.08f && tool.omega.Norm()<.08f;
        for (int k=0;k<f.count && still;++k) {
            const auto& g=f.p[k];
            still=g.vx*g.vx+g.vy*g.vy+g.vz*g.vz<.04f;
        }
        quiet=still?quiet+1:0;
        if (cmd.finish && quiet>=6) {
            f.finalFrame=1;
            if (!f.Valid(j,engine,n)) f.finalFrame=0;
        }
        if (!Publish(f)) return 5;
        if (f.finalFrame) return 0;
    }
    return 15;
}

// A bucket pose changes every 15 solver steps. Read particles back at 30 Hz
// and sample the tooth reaction before moving either mesh again.
template<class Simulation>
int Simulate(const Job& job, Engine engine, bool test, Job* unload = nullptr) {
    if (!job.Valid()) return 3;
    float toothPeak = 0;
    Simulation solver(job);
    Frame f;
    f.engine = engine;
    f.count = job.count;
    int quiet = 0;
    bool fell = false;
    for (int n=1; n<=Frames; ++n) {
        f.number = n;
        f.toothN = 0;
        const bool dig = job.stage == Stage::Dig;
        if (dig) {
            for (int i=0; i<Samples; ++i) {
                Grain a = Motion(n,i);
                a.x += job.x;
                a.y += job.y;
                a.z += job.z;
                const float reaction = solver.Move(a);
                if (!(reaction >= 0 && reaction < 1.e8f)) return 9;
                if (reaction > f.toothN) f.toothN = reaction;
            }
            if (f.toothN > toothPeak) toothPeak = f.toothN;
            f.finalFrame = n == DigFrames;
        }
        if (!solver.Step(f) || !f.Valid(job,engine,n)) return 4;
        if (dig) {
            if (f.finalFrame && toothPeak < .01f) return 10;
            if (!test && !Publish(f)) return 5;
            if (!f.finalFrame) continue;
            int held = 0;
            const auto tool = job.Tool(DigFrames);
            for (int i=0; i<f.count; ++i) {
                const auto& g = f.p[i];
                if (!job.Inside(g)) continue;
                if (unload) unload->cargo[held] = {g.x-tool.x,g.y-tool.y,g.z-tool.z,0,0,0};
                ++held;
            }
            if (unload) {
                unload->stage = Stage::Unload;
                unload->count = held;
                unload->kg = job.kg;
            }
            std::printf("DEM cut engine=%d held=%d/%d toothPeakN=%.3f\n",int(engine),held,f.count,toothPeak);
            return test && held == 0 ? 11 : 0;
        }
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
        if (job.stage==Stage::Manual) return Live<Simulation>(job,engine);
        if (test) {
            // The hardware check must also be able to release the very same load.
            Job unload = Fixture();
            const int cut = Simulate<Simulation>(CutFixture(), engine, true, &unload);
            if (cut) return cut;
            const int drop = Simulate<Simulation>(unload, engine, true);
            if (drop) return drop;
        }
        return Simulate<Simulation>(job, engine, test);

    } catch (const std::exception& e) { std::fprintf(stderr,"%s\n",e.what()); }
    catch (...) {}
    return 8;
}
}
