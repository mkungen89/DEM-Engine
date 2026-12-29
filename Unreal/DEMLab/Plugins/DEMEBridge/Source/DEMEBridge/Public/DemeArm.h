// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

// Four hydraulic axes in SI units. Angle order is slew, boom, relative stick,
// relative bucket. Positive pitch raises local +X (the cutting edge faces -X).
namespace DemeArm {
constexpr float Dt = 1.f/960;
constexpr float ReliefMPa = 21.f;
constexpr int MaxTicks = 18000;
constexpr float Boom = 1.5f, Stick = 1.25f;
constexpr float Lo[4] = {-.67f,-.12f,-2.36f,-.55f};
constexpr float Hi[4] = { .67f,1.35f,-.20f, 2.85f};
constexpr float Displacement[4] = {.00023f,.00043f,.00025f,.00011f}; // m3 per radian
constexpr float Speed[4] = {.58f,.52f,.83f,1.24f};
struct Vec {
    float x=0,y=0,z=0;
    Vec operator+(Vec b) const { return {x+b.x,y+b.y,z+b.z}; }
    Vec operator-(Vec b) const { return {x-b.x,y-b.y,z-b.z}; }
    Vec operator*(float f) const { return {x*f,y*f,z*f}; }
    float Dot(Vec b) const { return x*b.x+y*b.y+z*b.z; }
    Vec Cross(Vec b) const { return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x}; }
    float Norm() const { return std::sqrt(Dot(*this)); }
};
struct Input {
    std::uint32_t version=0;
    int tick=0, finish=0;
    float axis[4]{};
    bool Valid(std::uint32_t v,int n) const {
        if (version!=v || tick!=n || (finish!=0 && finish!=1)) return false;
        for (float a:axis) if (!(std::abs(a)<=1)) return false;
        return true;
    }
};
struct Reaction {
    Vec force, moment; // world frame, moment about the tool mesh origin
    float tooth=0;
    bool Valid() const { return force.Norm()<1.e8f && moment.Norm()<1.e8f && tooth>=0 && tooth<1.e8f; }
};
struct Pose {
    Vec elbow,wrist,centre,forward,side,up,velocity,omega;
    float yaw=0,pitch=0;
    Vec World(Vec v) const { return centre+forward*v.x+side*v.y+up*v.z; }
    Vec LocalVector(Vec v) const { return {forward.Dot(v),side.Dot(v),up.Dot(v)}; }
    Vec Local(Vec v) const { return LocalVector(v-centre); }
    // Both adapters use this same rotation, with the scalar last in DEMSolver.
    void Quaternion(float& x,float& y,float& z,float& w) const {
        const float sy=std::sin(yaw*.5f), cy=std::cos(yaw*.5f);
        const float sp=std::sin(pitch*.5f), cp=std::cos(pitch*.5f);
        x=sy*sp; y=-cy*sp; z=sy*cp; w=cy*cp;
    }
};
struct State {
    Vec base;
    float q[4]{}, v[4]{}, pressure[4]{};
    float peakMPa=0, loadNm=0;
    int relief=0;
    bool Valid() const {
        if (!(base.Norm()<12 && peakMPa>=0 && peakMPa<=ReliefMPa && loadNm>=0 && loadNm<1.e9f &&
              (relief==0 || relief==1))) return false;
        for (int i=0;i<4;++i)
            if (!(q[i]>=Lo[i] && q[i]<=Hi[i] && std::abs(v[i])<=3 && std::abs(pressure[i])<=ReliefMPa)) return false;
        return true;
    }
    Pose Tool() const {
        Pose p;
        p.yaw=q[0]; p.pitch=q[1]+q[2]+q[3];
        const Vec radial{std::cos(q[0]),std::sin(q[0]),0}, vertical{0,0,1};
        p.side={-radial.y,radial.x,0};
        auto link=[&](float a){ return radial*std::cos(a)+vertical*std::sin(a); };
        p.forward=link(p.pitch);
        p.up=vertical*std::cos(p.pitch)-radial*std::sin(p.pitch);
        p.elbow=base+link(q[1])*Boom;
        p.wrist=p.elbow+link(q[1]+q[2])*Stick;
        p.centre=p.wrist-p.forward*.16f-p.up*.37f;
        p.omega=vertical*v[0]-p.side*(v[1]+v[2]+v[3]);
        p.velocity=vertical.Cross(p.centre-base)*v[0]-p.side.Cross(p.centre-base)*v[1]
            -p.side.Cross(p.centre-p.elbow)*v[2]-p.side.Cross(p.centre-p.wrist)*v[3];
        return p;
    }
};

// Virtual work J^T W for each joint, including moments applied at the shell.
inline float Torque(const State& s,const Pose& p,const Reaction& r,int i) {
    const Vec joint=i<2?s.base:(i==2?p.elbow:p.wrist);
    const Vec axis=i==0?Vec{0,0,1}:p.side*(-1);
    return axis.Dot((p.centre-joint).Cross(r.force)+r.moment);
}
inline float Gravity(const State& s,const Pose& p,int i) {
    if (!i) return 0;
    const Vec joint=i==1?s.base:(i==2?p.elbow:p.wrist);
    const Vec radial{p.side.y,-p.side.x,0};
    float load=47*radial.Dot(p.World({0,0,.13f})-joint);
    if (i<=2) load+=63*radial.Dot((p.wrist+p.elbow)*.5f-joint);
    if (i==1) load+=95*radial.Dot((p.elbow+s.base)*.5f-joint);
    return -9.80665f*load;
}

// Inverse kinematics only for initial placement and the repeatable self-test.
// Interactive valve inputs act directly on all four joints.
inline State Place(Vec base,float yaw,float reach,float z,float pitch) {
    State s;
    s.base=base;
    const float x=reach+.16f*std::cos(pitch)-.37f*std::sin(pitch);
    const float h=z-base.z+.16f*std::sin(pitch)+.37f*std::cos(pitch);
    s.q[0]=yaw;
    s.q[2]=-std::acos(std::clamp((x*x+h*h-Boom*Boom-Stick*Stick)/(2*Boom*Stick),-1.f,1.f));
    s.q[1]=std::atan2(h,x)-std::atan2(Stick*std::sin(s.q[2]),Boom+Stick*std::cos(s.q[2]));
    s.q[3]=pitch-s.q[1]-s.q[2];
    const auto p=s.Tool();
    for (int i=0;i<4;++i) s.pressure[i]=-Gravity(s,p,i)/(1.e6f*Displacement[i]);
    return s;
}

// Lumped differential pressure and reflected inertia. Meter shared pump flow,
// close the valve at neutral, and vent excess pressure through the relief valve.
// Pressure integrates the flow mismatch and the measured load acts back on speed.
inline void Step(State& s,const Input& u,const Reaction& reaction) {
    constexpr float inertia[4]={410,320,95,11};
    constexpr float volume[4]={.0014f,.0025f,.0014f,.00065f};
    constexpr float damping[4]={4300,4100,1420,235};
    const Pose p=s.Tool();
    float requested=0;
    for (int i=0;i<4;++i) requested+=std::abs(u.axis[i])*Speed[i]*Displacement[i];
    const float share=.00048f/std::max(.00048f,requested);
    const State before=s;
    s.relief=0;
    s.loadNm=0;
    for (int i=0;i<4;++i) {
        const float d=Displacement[i];
        const float opposing=u.axis[i]>=0?s.pressure[i]:-s.pressure[i];
        const float valve=std::sqrt(std::clamp(1-opposing/ReliefMPa,0.f,1.f));
        const float flow=share*u.axis[i]*Speed[i]*d*valve;
        const float dp=Dt*720.f/volume[i]*(flow-d*s.v[i]); // effective bulk modulus in MPa
        s.pressure[i]=std::clamp(s.pressure[i]+dp,-ReliefMPa,ReliefMPa);
        const float mag=std::abs(s.pressure[i]);
        s.peakMPa=std::max(s.peakMPa,mag);
        if (mag>=ReliefMPa-.05f) s.relief=1;
        const float load=Torque(before,p,reaction,i);
        s.loadNm=std::max(s.loadNm,std::abs(load));
        const float drive=s.pressure[i]*1.e6f*d+Gravity(before,p,i)+load-damping[i]*s.v[i];
        s.v[i]=std::clamp(s.v[i]+Dt*drive/inertia[i],-2*Speed[i],2*Speed[i]);
        s.q[i]=std::clamp(s.q[i]+Dt*s.v[i],Lo[i],Hi[i]);
        if ((s.q[i]==Lo[i] && s.v[i]<0) || (s.q[i]==Hi[i] && s.v[i]>0)) s.v[i]=0;
    }
}
}
