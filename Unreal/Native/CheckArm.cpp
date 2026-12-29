// SPDX-License-Identifier: BSD-3-Clause
#include "PourRunner.h"
#include <cstdlib>
#include <limits>
#include <stdexcept>

namespace {
using namespace DemeArm;
using namespace DemePour;

void Require(bool condition,const char* message) {
    if (!condition) throw std::runtime_error(message);
}

// A controlled wrench and stationary grains exercise real worker I/O and
// feedback without a GPU. Physical pickup is required separately by Arm Check.
struct FixtureSolver {
    Job job;
    int calls=0;
    explicit FixtureSolver(const Job& j) : job(j) {}
    bool Interact(const Pose&,Reaction& r) {
        if (++calls>100*Samples) return true;
        r.force={0,0,-200};
        r.tooth=200;
        return true;
    }
    bool Step(Frame& f) {
        for(int i=0;i<f.count;++i) {
            f.p[i]=job.Seed(i);
            f.p[i].z=job.Radius();
        }
        return true;
    }
};

void WorkerTest() {
    Job j=CutFixture();
    j.stage=Stage::Manual;
    j.nx=j.ny=95;
    j.x=2.49f; j.y=1.79f; j.count=20;
    j.arm=Place({1,2.35f,.60f},-.36f,2.15f,.48f,0);
    Require(j.Valid(),"job");
    for(int n=1;n<=120;++n) {
        Input u;
        u.version=Version; u.tick=n; u.finish=n==120;
        if (n<40) u.axis[0]=.5f;
        std::ofstream out(std::to_string(n)+".input",std::ios::binary);
        out.write(reinterpret_cast<const char*>(&u),sizeof(u));
        Require(out.good(),"command");
    }
    Require(Live<FixtureSolver>(j,Engine::ChronoHIP)==0,"live session");
    Frame f;
    for(int i=1;i<=120;++i) {
        const auto path=std::to_string(i)+".frame";
        std::ifstream in(path,std::ios::binary);
        Require(bool(in.read(reinterpret_cast<char*>(&f),sizeof(f))),"frame");
        in.close();
        std::remove(path.c_str());
        Require(f.Valid(j,Engine::ChronoHIP,i) && f.finalFrame==(i==120),"sequence");
        if (i<=100) Require(f.toothN==200 && f.arm.loadNm>0,"force feedback");
    }
    Require(f.arm.q[0]>j.arm.q[0]+.12f,"slew");
    f.arm.pressure[2]=22;
    Require(!f.Valid(j,Engine::ChronoHIP,120),"unsafe pressure");
}

void Mechanics() {
    auto s=Place({1,2.35f,.60f},-.36f,2.15f,.48f,0);
    Input u;
    u.axis[1]=std::numeric_limits<float>::quiet_NaN();
    Require(!u.Valid(0,0),"invalid valve");
    u={};
    const Pose p=s.Tool();
    const Vec point={-.385f,.1f,-.026f};
    Require((p.Local(p.World(point))-point).Norm()<1.e-5f,"rotation inverse");
    // Finite differences check the sign and joint lever of the entire wrench.
    const Vec force={220,-95,-600};
    Reaction r{force,(p.World(point)-p.centre).Cross(force),400};
    for(int i=0;i<4;++i) {
        auto plus=s,minus=s;
        plus.q[i]+=.001f; minus.q[i]-=.001f;
        const Vec dx=(plus.Tool().World(point)-minus.Tool().World(point))*500;
        Require(std::abs(Torque(s,p,r,i)-dx.Dot(force))<.3f,"virtual work");
    }
    auto neutral=s;
    for(int k=0;k<960;++k) Step(neutral,u,{});
    Require((neutral.Tool().centre-p.centre).Norm()<.001f,"load holding");
    State free=s,heavy=s;
    u.axis[1]=1;
    for(int k=0;k<480;++k) {
        Step(free,u,{});
        Step(heavy,u,{{0,0,-1300},{},0});
    }
    Require(free.q[1]>heavy.q[1]+.01f && heavy.pressure[1]>free.pressure[1],"loaded boom");
    auto stop=s;
    for(int k=0;k<8000;++k) {
        for (auto& valve:u.axis) valve=k<4000?1.f:-1.f;
        Step(stop,u,{});
        Require(stop.Valid(),"limits");
    }
    Require(stop.peakMPa>20.9f && stop.peakMPa<=ReliefMPa,"pressure relief");
    std::printf("PASS hydraulic pressure %.1f / %.1f bar, stop %.1f bar\n",
                free.pressure[1]*10,heavy.pressure[1]*10,stop.peakMPa*10);
}
}

int main() {
    try {
        Mechanics();
        WorkerTest();
        std::puts("PASS 120 live control packets and synthetic DEM responses");
    } catch (const std::exception& e) {
        std::fprintf(stderr,"FAIL %s\n", e.what());
        return 1;
    }
}
