// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "DemePour.h"

namespace DemeArm {
// Support the rigid tool on the substrate below the granular layer. These
// reaction forces enter the cylinders, never the separate DEM tooth meter.
inline void SupportedStep(State& s,const Input& input,Reaction r,const DemePour::Job& bed) {
    const auto p=s.Tool();
    auto support=[&](Vec local) {
        const Vec a=p.World(local);
        const float overlap=bed.Surface(a.x,a.y)-a.z;
        if (overlap<=0) return;
        const Vec lever=a-p.centre;
        const float speed=(p.velocity+p.omega.Cross(lever)).z;
        const float n=std::clamp(280000.f*overlap-3000.f*speed,0.f,15000.f);
        r.force.z+=n;
        r.moment=r.moment+lever.Cross({0,0,n});
    };
    for (int i=0;i<DemePour::Teeth;++i) support({-.385f,DemePour::ToothY(i),-.026f});
    for (float side:{-.255f,.255f}) {
        support({-.27f,side,0});
        support({.25f,side,0});
        support({.25f,side,.29f});
        support({-.27f,side,.29f});
    }
    const State before=s;
    Step(s,input,r);
    if (!bed.InBounds(s.Tool())) {
        s=before;
        for (auto& speed:s.v) speed=0;
    }
}

// Deterministic valve commands for the hardware smoke test. They pass through
// the same pressure, joint limits and reaction feedback as interactive inputs.
inline Input Exercise(const State& state,int tick,float floorZ) {
    const float t=float(tick)/DemePour::Rate;
    auto ramp=[t](float start,float duration){return DemePour::Ease((t-start)/duration);};
    const float lower=ramp(.15f,1.55f), pull=ramp(1.75f,1.95f), lift=ramp(3.8f,1.65f);
    const float swing=ramp(5.6f,2.5f), dump=ramp(8.3f,2.5f);
    const float reach=2.15f-.63f*pull+.18f*lift;
    const float pitch=.27f*lower-.27f*pull-.43f*lift+1.80f*dump;
    const float z=.48f*(1-lower)+(floorZ+.12f)*lower-.09f*pull+.80f*lift;
    const State goal=Place(state.base,-.36f+.8f*swing,reach,z,pitch);
    Input cmd;
    cmd.version=DemePour::Version;
    cmd.tick=tick;
    for(int i=0;i<4;++i)
        cmd.axis[i]=std::clamp(7.f*(goal.q[i]-state.q[i])/Speed[i],-1.f,1.f);
    cmd.finish=t>12;
    return cmd;
}
}
