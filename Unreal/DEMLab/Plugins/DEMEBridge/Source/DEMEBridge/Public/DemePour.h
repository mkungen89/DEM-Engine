// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <cmath>
#include <cstdint>

// Binary exchange between the game and a dedicated solver process. SI, local grid, Z up.
// Never pass engine or solver objects across this boundary.
namespace DemePour {
constexpr std::uint32_t Version = 0x44504701;
constexpr int MaxCount = 768;
constexpr int Side = 97;
constexpr int Rate = 30;
constexpr int Frames = 90;
enum class Engine : int { Auto = 0, ChronoHIP = 1, ChronoCUDA = 2, SolverCUDA = 3, CPU = 4 };
struct Grain { float x,y,z,vx,vy,vz; };
struct Job {
    std::uint32_t version = Version;
    int count = 0, nx = 0, ny = 0;
    float pitch = 0, kg = 0, x = 0, y = 0, z = 0;
    float heights[Side * Side]{};
    float Width() const { return (nx-1) * pitch; }
    float Length() const { return (ny-1) * pitch; }
    float Radius() const { return std::cbrt(kg * 3.f / (12.5663706f * 2600.f)); }
    int Columns() const {
        const int n = int(.50f / (2.08f * Radius()));
        return n > 12 ? 12 : n;
    }
    Grain Seed(int i) const {
        const int n = Columns(), row = i / n;
        const float spacing = Radius() * 2.08f;
        const float dx = (i%n - (n-1)*.5f) * spacing;
        const float dy = (row%n - (n-1)*.5f) * spacing;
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
    bool Valid() const {
        if (version != Version || count < 1 || count > MaxCount || nx < 3 || ny < 3 || nx > Side || ny > Side ||
            !(pitch >= .024f && pitch <= .251f && kg >= .03f && kg <= 1.0f &&
              x >= .27f && x <= Width()-.27f && y >= .27f && y <= Length()-.27f && z > -2 && z < 5)) return false;
        for (int i=0; i<nx*ny; ++i)
            if (!(heights[i] >= -2.f && heights[i] <= 4.f)) return false;
        for (int i=0; i<count; ++i) {
            const Grain p = Seed(i);
            if (!(p.z < 6 && p.z > Surface(p.x,p.y) + Radius())) return false;
        }
        return true;
    }
};
struct Frame {
    std::uint32_t version = Version;
    Engine engine = Engine::CPU;
    int number = 0, count = 0, finalFrame = 0;
    Grain p[MaxCount]{};
    bool Valid(const Job& job, Engine expected, int index) const {
        if (engine < Engine::ChronoHIP || engine > Engine::SolverCUDA ||
            version != Version || number != index || index < 1 || index > Frames || engine != expected ||
            count != job.count || count < 1 || count > MaxCount || (finalFrame != 0 && finalFrame != 1)) return false;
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
        return !finalFrame || (index >= 18 && grounded && sum2 < .32*.32*count);
    }
};
static_assert(sizeof(Grain)==24 && sizeof(Job)==36+Side*Side*4 && sizeof(Frame)==20+MaxCount*24, "Pour ABI");
}
