// SPDX-License-Identifier: BSD-3-Clause
#include "../Native/PourRunner.h"
#include "chrono_dem/physics/ChSystemDem.h"
#include <memory>
#include <vector>

namespace {
using namespace DemePour;
using namespace chrono::dem;
using chrono::ChVector3f;
struct Pour {
    ChSystemDemMesh sys;
    int shell = -1, teeth = -1;

    // Rigid moving triangle soups share a transform but report separate reactions.
    int AddTool(bool cuttingEdge) {
        auto mesh = std::make_shared<chrono::ChTriangleMeshConnected>();
        Bucket(cuttingEdge,[&](float x,float y,float z){ mesh->GetCoordsVertices().emplace_back(x,y,z); },
               [&](int a,int b,int c){ mesh->GetIndicesVertices().emplace_back(a,b,c); });
        return int(sys.AddMesh(mesh, 1200.f));
    }
    explicit Pour(const Job& j)
        : sys(j.Radius(),2600.f,ChVector3f(j.Width(),j.Length(),10.f),
              ChVector3f(j.Width()*.5f,j.Length()*.5f,2.f)) {
        sys.SetBDFixed(true);
        sys.SetDefragmentOnInitialize(false);
        sys.SetKn_SPH2SPH(2e5); sys.SetKn_SPH2WALL(2e5); sys.SetKn_SPH2MESH(2e5);
        sys.SetGn_SPH2SPH(210); sys.SetGn_SPH2WALL(210); sys.SetGn_SPH2MESH(210);
        sys.SetKt_SPH2SPH(8e4); sys.SetKt_SPH2WALL(8e4); sys.SetKt_SPH2MESH(8e4);
        sys.SetGt_SPH2SPH(70); sys.SetGt_SPH2WALL(70); sys.SetGt_SPH2MESH(70);
        sys.SetStaticFrictionCoeff_SPH2SPH(.56f);
        sys.SetStaticFrictionCoeff_SPH2WALL(.45f);
        sys.SetStaticFrictionCoeff_SPH2MESH(.65f);
        sys.SetRollingMode(CHDEM_ROLLING_MODE::SCHWARTZ);
        sys.SetRollingCoeff_SPH2SPH(.045f); sys.SetRollingCoeff_SPH2WALL(.045f); sys.SetRollingCoeff_SPH2MESH(.045f);
        sys.SetSpinningCoeff_SPH2SPH(0); sys.SetSpinningCoeff_SPH2WALL(0); sys.SetSpinningCoeff_SPH2MESH(0);
        sys.SetCohesionRatio(0);
        sys.SetAdhesionRatio_SPH2MESH(0); sys.SetAdhesionRatio_SPH2WALL(0);
        sys.SetFrictionMode(CHDEM_FRICTION_MODE::MULTI_STEP);
        sys.SetTimeIntegrator(CHDEM_TIME_INTEGRATOR::CENTERED_DIFFERENCE);
        sys.SetGravitationalAcceleration(ChVector3f(0,0,-9.80665f));
        sys.SetFixedStepSize(1.f/14400.f);
        std::vector<ChVector3f> x, v;
        for (int i=0; i<j.count; ++i) {
            const auto p = j.Seed(i);
            x.emplace_back(p.x,p.y,p.z);
            v.emplace_back(p.vx,p.vy,p.vz);
        }
        sys.SetParticles(x,v);
        auto ground = std::make_shared<chrono::ChTriangleMeshConnected>();
        Terrain(j,[&](float a,float b,float c){ ground->GetCoordsVertices().emplace_back(a,b,c); },
                  [&](int a,int b,int c){ ground->GetIndicesVertices().emplace_back(a,b,c); });
        sys.UseMeshNormals(false);
        sys.EnableMeshCollision(true);
        const auto id = sys.AddMesh(ground,100000.f);
        if (j.stage == Stage::Dig || j.stage == Stage::Manual) {
            shell = AddTool(false);
            teeth = AddTool(true);
        }
        sys.Initialize();
        const chrono::ChVector3d zero(0,0,0);
        sys.ApplyMeshMotion(id,zero,chrono::ChQuaternion<>(1,0,0,0),zero,zero);
    }
    // Chrono holds a prescribed mesh pose between updates.
    float Move(const Grain& a) {
        const chrono::ChVector3d position(a.x,a.y,a.z), velocity(a.vx,0,a.vz), zero(0,0,0);
        const chrono::ChQuaternion<> identity(1,0,0,0);
        for (int id : {shell,teeth})
            sys.ApplyMeshMotion(id,position,identity,velocity,zero);
        if (!(sys.AdvanceSimulation(1.f/(Rate*Samples))>0)) return -1;
        chrono::ChVector3d force, torque;
        sys.CollectMeshContactForces(teeth,force,torque);
        return float(force.Length());
    }
    // Each family reports a world wrench about its pose origin. Integrate
    // both on the same linkage without counting terrain reactions twice.
    bool Interact(const DemeArm::Pose& p, DemeArm::Reaction& r) {
        float x,y,z,w;
        p.Quaternion(x,y,z,w);
        const chrono::ChVector3d pos(p.centre.x,p.centre.y,p.centre.z);
        const chrono::ChVector3d vel(p.velocity.x,p.velocity.y,p.velocity.z);
        const chrono::ChVector3d omega(p.omega.x,p.omega.y,p.omega.z);
        for (int id : {shell,teeth})
            sys.ApplyMeshMotion(id,pos,chrono::ChQuaternion<>(w,x,y,z),vel,omega);
        if (!(sys.AdvanceSimulation(DemeArm::Dt)>0)) return false;
        for (int id : {shell,teeth}) {
            chrono::ChVector3d f,t;
            sys.CollectMeshContactForces(id,f,t);
            r.force=r.force+DemeArm::Vec{float(f.x()),float(f.y()),float(f.z())};
            r.moment=r.moment+DemeArm::Vec{float(t.x()),float(t.y()),float(t.z())};
            if (id==teeth) r.tooth=float(f.Length());
        }
        return r.Valid();
    }
    bool Step(Frame& f) {
        if (sys.GetNumParticles()!=size_t(f.count) || (shell<0 && !(sys.AdvanceSimulation(1.f/Rate)>0))) return false;
        for (int i=0; i<f.count; ++i) {
            const auto x = sys.GetParticlePosition(i), v = sys.GetParticleVelocity(i);
            f.p[i] = {x.x(),x.y(),x.z(),v.x(),v.y(),v.z()};
        }
        return true;
    }
};
}
int main(int argc,char** argv) {
#if defined(CHRONO_USE_HIP)
    return DemePour::Run<Pour>(argc,argv,DemePour::Engine::ChronoHIP);
#else
    return DemePour::Run<Pour>(argc,argv,DemePour::Engine::ChronoCUDA);
#endif
}
