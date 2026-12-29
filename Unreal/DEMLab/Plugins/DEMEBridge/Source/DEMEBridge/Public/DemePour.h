// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "DemeArm.h"
#include <cmath>
#include <cstdint>

// Binary exchange between the game and a dedicated solver process. SI, local grid, Z up.
// Never pass engine or solver objects across this boundary.
namespace DemePour {
constexpr std::uint32_t Version = 0x44504703;
constexpr int MaxCount = 768;
constexpr int Side = 97;
constexpr int Rate = 30;
constexpr int Frames = 90;
enum class Engine : int { Auto = 0, ChronoHIP = 1, ChronoCUDA = 2, SolverCUDA = 3, CPU = 4 };
struct Grain { float x,y,z,vx,vy,vz; };
enum class Stage : int { Pour, Dig, Unload, Manual };
constexpr int LiftFrame = 42;
constexpr int DigFrames = 84;
constexpr int Samples = 32;  // 15 integration steps per mesh update
constexpr float Floor = .027f;
constexpr float Reach = .70f;
constexpr float ToothWidth = .078f;
constexpr float ToothLength = .115f;
constexpr int Teeth = 5;
inline float ToothY(int i) { return .10f * (i-2); }

// Prescribed stroke, in frames from the start of the operation. Coordinates are
// relative to the centre of the released bed. The bucket opens towards -X.
inline float Ease(float t) {
    if (t <= 0) return 0;
    if (t >= 1) return 1;
    return t*t*(3-2*t);
}
inline Grain Stroke(float frame) {
    const float sweep = Ease((frame-6)/36);
    const float lift = Ease((frame-LiftFrame)/30);
    return {Reach*(1-sweep),0,Floor+(.65f-Floor)*lift,0,0,0};
}
inline Grain Motion(int frame, int substep) {
    const float t = float(frame-1) + float(substep)/Samples;
    Grain a = Stroke(t);
    const Grain b = Stroke(t+1.f/Samples);
    a.vx = (b.x-a.x)*(Samples*Rate);
    a.vz = (b.z-a.z)*(Samples*Rate);
    return a;
}
struct Job {
    std::uint32_t version = Version;
    int count = 0, nx = 0, ny = 0;
    float pitch = 0, kg = 0, x = 0, y = 0, z = 0;
    float heights[Side * Side]{};
    Stage stage = Stage::Pour;
    DemeArm::State arm;
    Grain cargo[MaxCount]{}; // actual retained centres, local to the raised bucket
    Grain Tool(float frame) const {
        Grain a = Stroke(frame);
        a.x += x;
        a.y += y;
        a.z += z;
        return a;
    }
    bool Inside(const Grain& p) const {
        const Grain a = Tool(DigFrames);
        const float r = Radius();
        return std::abs(p.x-a.x) <= .27f && std::abs(p.y-a.y) <= .26f &&
               p.z >= a.z+.5f*r && p.z <= a.z+.30f && std::abs(p.vz)<.35f;
    }
    float Width() const { return (nx-1) * pitch; }
    float Length() const { return (ny-1) * pitch; }
    float Radius() const { return std::cbrt(kg * 3.f / (12.5663706f * 2600.f)); }
    int Columns() const {
        const int n = int(.50f / (2.08f * Radius()));
        return n > 12 ? 12 : n;
    }
    Grain Seed(int i) const {
        if (stage == Stage::Unload)
            return {x+cargo[i].x,y+cargo[i].y,z+cargo[i].z,0,0,0};
        const int n = Columns(), row = i / n;
        const float spacing = Radius() * 2.08f;
        const float dx = (i%n - (n-1)*.5f) * spacing;
        const float dy = (row%n - (n-1)*.5f) * spacing;
        if (stage == Stage::Dig || stage == Stage::Manual)
            return {x+dx,y+dy,Surface(x+dx,y+dy)+spacing*(.55f+row/n),0,0,0};
        return {x + dx, y + dy, z + spacing * (.55f + row/n), dx*.12f, dy*.12f, 0};
    }
    float Surface(float px, float py) const {
        int i = int(px/pitch), j = int(py/pitch);
        if (i >= nx-1) i = nx-2;
        if (j >= ny-1) j = ny-2;
        const float u = px/pitch - i, v = py/pitch - j;
        const float* h = heights + j*nx + i;
        return u >= v ? (1-u)*h[0] + (u-v)*h[1] + v*h[nx+1]
                      : (1-v)*h[0] + (v-u)*h[nx] + u*h[nx+1];
    }
    bool InBounds(const DemeArm::Pose& pose) const {
        const auto c=pose.centre;
        return c.x>=.5f && c.y>=.5f && c.x<=Width()-.5f && c.y<=Length()-.5f && c.z> -2 && c.z<5;
    }
    bool Valid() const {
        if (version != Version || count < 1 || count > MaxCount || nx < 3 || ny < 3 || nx > Side || ny > Side ||
            !(pitch >= .024f && pitch <= .251f && kg >= .03f && kg <= 1.0f &&
              x >= .27f && x <= Width()-.27f && y >= .27f && y <= Length()-.27f && z > -2 && z < 5)) return false;
        if (stage < Stage::Pour || stage > Stage::Manual) return false;
        if (stage == Stage::Manual && (!arm.Valid() || !InBounds(arm.Tool()))) return false;
        if (stage == Stage::Dig && !(x >= .39f && x+Reach+.28f <= Width() &&
                                     y >= .28f && y+.28f <= Length() && z <= 4)) return false;
        for (int i=0; i<nx*ny; ++i)
            if (!(heights[i] >= -2.f && heights[i] <= 4.f)) return false;
        for (int i=0; i<count; ++i) {
            const Grain p = Seed(i);
            if (!(p.x >= 0 && p.x <= Width() && p.y >= 0 && p.y <= Length() &&
                  p.z < 6 && p.z > Surface(p.x,p.y) + Radius())) return false;
        }
        return true;
    }
};
struct Frame {
    std::uint32_t version = Version;
    Engine engine = Engine::CPU;
    int number = 0, count = 0, finalFrame = 0;
    float toothN = 0; // maximum sampled reaction magnitude on the tooth mesh during this frame
    DemeArm::State arm;
    int held=0;
    Grain p[MaxCount]{};
    // Count centres in the moving shell in tool coordinates. The entire bed
    // remains in the same GPU system, including spilled grains.
    int Occupancy() const {
        const auto pose=arm.Tool();
        int n=0;
        for(int i=0;i<count;++i) {
            const auto v=pose.Local({p[i].x,p[i].y,p[i].z});
            if (v.x>=-.27f && v.x<=.25f && std::abs(v.y)<=.255f && v.z>0 && v.z<=.30f) ++n;
        }
        return n;
    }
    bool Valid(const Job& job, Engine expected, int index) const {
        if (engine < Engine::ChronoHIP || engine > Engine::SolverCUDA ||
            version != Version || number != index || index < 1 || index > (job.stage==Stage::Manual ? DemeArm::MaxTicks : Frames) || engine != expected ||
            count != job.count || count < 1 || count > MaxCount || (finalFrame != 0 && finalFrame != 1)) return false;
        if (!(toothN >= 0 && toothN < 1.e8f)) return false;
        if (job.stage == Stage::Dig && (index > DigFrames || finalFrame != (index == DigFrames))) return false;
        if (job.stage == Stage::Manual && (!arm.Valid() || (arm.base-job.arm.base).Norm()>.0001f ||
            !job.InBounds(arm.Tool()) || held!=Occupancy() || (finalFrame && held))) return false;
        double sum2 = 0;
        bool grounded = false;
        for (int i=0; i<count; ++i) {
            const auto& g = p[i];
            if (!(g.x >= 0 && g.x <= job.Width() && g.y >= 0 && g.y <= job.Length() &&
                  g.z >= job.Surface(g.x,g.y) - .01f && g.z <= 7 &&
                  std::abs(g.vx) < 30 && std::abs(g.vy) < 30 && std::abs(g.vz) < 30)) return false;
            if (finalFrame) {
                const float speed2 = g.vx*g.vx + g.vy*g.vy + g.vz*g.vz;
                if (speed2 >= 1.5f) return false;
                sum2 += speed2;
                grounded |= g.z-job.Surface(g.x,g.y) <= 1.6f*job.Radius();
            }
        }
        return !finalFrame || (index >= 18 && (job.stage == Stage::Dig || grounded) && sum2 < .32*.32*count);
    }
};
static_assert(sizeof(Grain)==24 && sizeof(DemeArm::State)==72 && sizeof(DemeArm::Input)==28 &&
    sizeof(Job)==112+Side*Side*4+MaxCount*24 && sizeof(Frame)==100+MaxCount*24, "Pour ABI");
}
