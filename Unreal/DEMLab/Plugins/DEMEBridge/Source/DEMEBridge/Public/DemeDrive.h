// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <cmath>

namespace DemeDrive {
constexpr int Version = 1;
using Create = void* (*)(int, double, double, double);
using Step = int (*)(void*, double, double, double*);
using Destroy = void (*)(void*);

// Wheel contact in SI. Opposing loads can stall a drive but never propel it.
inline double Force(double command, double velocity, double dragN, double massKg, double speedLimit, double dt) {
    const double target = speedLimit * std::fmax(-1., std::fmin(1., command));
    const double requested = massKg * (target - velocity) / std::fmax(0.10, dt);
    const double freeVelocity = velocity + requested * dt / massKg;
    const double drag = std::fmin(std::fmax(0., dragN), std::fabs(freeVelocity) * massKg / dt);
    return requested - std::copysign(drag, freeVelocity);
}
}
