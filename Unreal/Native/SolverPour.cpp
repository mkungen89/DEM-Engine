// SPDX-License-Identifier: BSD-3-Clause
#include "PourRunner.h"
#include <DEM/API.h>
#include <vector>

namespace {
using namespace DemePour;
struct Pour {
    deme::DEMSolver solver;
    std::shared_ptr<deme::DEMTracker> shell, teeth;
    std::vector<float3> forces, torques;
    explicit Pour(const Job& j) {
        auto mat = solver.LoadMaterial({{"E",3.e6f},{"nu",.28f},{"CoR",.25f},{"mu",.56f},{"Crr",.045f}});
        auto ball = solver.LoadSphereType(j.kg,j.Radius(),mat);
        std::vector<float3> x,v;
        for (int i=0; i<j.count; ++i) {
            const auto p = j.Seed(i);
            x.push_back(make_float3(p.x,p.y,p.z));
            v.push_back(make_float3(p.vx,p.vy,p.vz));
        }
        solver.AddClumps(ball,x)->SetVel(v);
        deme::DEMMesh ground;
        Terrain(j,[&](float a,float b,float c){ ground.GetCoordsVertices().push_back(make_float3(a,b,c)); },
                  [&](int a,int b,int c){ ground.GetIndicesVertexes().push_back(make_int3(a,b,c)); });
        ground.nTri = ground.GetIndicesVertexes().size();
        ground.UseNormals(false);
        ground.SetMaterial(mat);
        ground.SetMass(100000.f);
        ground.SetMOI(make_float3(100000.f,100000.f,100000.f));
        ground.SetFamily(14);
        solver.SetFamilyFixed(14);
        solver.AddMesh(ground);
        if (j.stage == Stage::Dig || j.stage == Stage::Manual) {
            // Prescribed families keep the meshes kinematic but retain the
            // particle reaction. Both start clear of the undisturbed bed.
            auto tool = [&](bool edge, unsigned family) {
                deme::DEMMesh mesh;
                Bucket(edge,[&](float a,float b,float c){ mesh.GetCoordsVertices().push_back(make_float3(a,b,c)); },
                       [&](int a,int b,int c){ mesh.GetIndicesVertexes().push_back(make_int3(a,b,c)); });
                mesh.nTri = mesh.GetIndicesVertexes().size();
                mesh.UseNormals(false);
                mesh.SetMaterial(mat);
                mesh.SetMass(1200.f);
                mesh.SetMOI(make_float3(120,120,120));
                auto a = j.Tool(0);
                if (j.stage == Stage::Manual) {
                    const auto p = j.arm.Tool();
                    a.x=p.centre.x; a.y=p.centre.y; a.z=p.centre.z;
                }
                mesh.SetInitPos(make_float3(a.x,a.y,a.z));
                mesh.SetFamily(family);
                solver.SetFamilyPrescribedLinVel(family);
                solver.SetFamilyPrescribedAngVel(family);
                return solver.Track(solver.AddMesh(mesh));
            };
            shell = tool(false,15);
            teeth = tool(true,16);
        }
        solver.InstructBoxDomainDimension({0.f,j.Width()},{0.f,j.Length()},{-3.f,7.f});
        solver.InstructBoxDomainBoundingBC("top_open",mat);
        solver.SetGravitationalAcceleration(make_float3(0,0,-9.80665f));
        solver.SetMaxVelocity(15.f);
        solver.SetTimeStepSize(1./14400.);
        solver.Initialize();
    }
    // DEMSolver integrates the prescribed velocity within each subinterval.
    float Move(const Grain& a) {
        for (auto* mesh : {shell.get(),teeth.get()}) {
            mesh->SetPos(make_float3(a.x,a.y,a.z));
            mesh->SetVel(make_float3(a.vx,0,a.vz));
        }
        solver.RequestContactUpdate();
        solver.DoDynamicsThenSync(1./(Rate*Samples));
        teeth->ContactWrenches(forces,torques);
        if (forces.size()!=1) return -1;
        const auto v = forces.front();
        return std::sqrt(v.x*v.x+v.y*v.y+v.z*v.z);
    }
    // Angular velocity is owner-local in DEMSolver. The reduced forces
    // and moments are world quantities, matching the Chrono adapter.
    bool Interact(const DemeArm::Pose& p,DemeArm::Reaction& r) {
        float x,y,z,w;
        p.Quaternion(x,y,z,w);
        const auto local=p.LocalVector(p.omega);
        for (auto* mesh : {shell.get(),teeth.get()}) {
            mesh->SetPos(make_float3(p.centre.x,p.centre.y,p.centre.z));
            mesh->SetOriQ(make_float4(x,y,z,w));
            mesh->SetAngVel(make_float3(local.x,local.y,local.z));
            mesh->SetVel(make_float3(p.velocity.x,p.velocity.y,p.velocity.z));
        }
        solver.RequestContactUpdate();
        solver.DoDynamicsThenSync(1./(Rate*Samples));
        for (auto* mesh : {shell.get(),teeth.get()}) {
            mesh->ContactWrenches(forces,torques);
            if (forces.size()!=1 || torques.size()!=1) return false;
            const auto v=forces[0],t=torques[0];
            const DemeArm::Vec f{v.x,v.y,v.z};
            r.force=r.force+f;
            r.moment=r.moment+DemeArm::Vec{t.x,t.y,t.z};
            if (mesh==teeth.get()) r.tooth=f.Norm();
        }
        return r.Valid();
    }
    bool Step(Frame& f) {
        if (!shell) solver.DoDynamicsThenSync(1./Rate);
        const auto x = solver.GetClumpPositionsHandover();
        const auto v = solver.GetOwnerVelocity(0,f.count);
        if (x.size()!=size_t(f.count) || v.size()!=x.size()) return false;
        for (int i=0; i<f.count; ++i)
            f.p[i] = {x[i].x,x[i].y,x[i].z,v[i].x,v[i].y,v[i].z};
        return true;
    }
};
}
int main(int argc,char** argv) {
    return DemePour::Run<Pour>(argc,argv,DemePour::Engine::SolverCUDA);
}
