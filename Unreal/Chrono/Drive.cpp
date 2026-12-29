// SPDX-License-Identifier: BSD-3-Clause
#include "DemeDrive.h"
#include "Export.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChShaft.h"
#include <memory>

namespace {
struct Drive {
    chrono::ChSystemNSC system;
    std::shared_ptr<chrono::ChShaft> shaft = std::make_shared<chrono::ChShaft>();
    const double radius;
    Drive(double mass, double r, double limit) : radius(r) {
        shaft->SetInertia(mass * r * r);
        shaft->SetLimitSpeed(true);
        shaft->SetMaxSpeed(static_cast<float>(limit / r));
        system.Add(shaft);
    }
};
}
BRIDGE_API void* DriveCreate(int version, double mass, double radius, double limit) noexcept {
    if (version != DemeDrive::Version || !(mass > 0 && radius > 0 && limit > 0 && std::isfinite(mass*radius*limit)))
        return nullptr;
    try { return new Drive(mass, radius, limit); } catch (...) { return nullptr; }
}
BRIDGE_API int DriveStep(void* handle, double force, double dt, double* velocity) noexcept {
    if (!handle || !velocity || !std::isfinite(force) || !(dt > 0 && dt <= 0.1))
        return -1;
    try {
        auto& d = *static_cast<Drive*>(handle);
        d.shaft->SetAppliedLoad(force * d.radius);
        if (!d.system.DoStepDynamics(dt, false))
            return -2;
        *velocity = d.shaft->GetPosDt() * d.radius;
        return std::isfinite(*velocity) ? 0 : -3;
    } catch (...) { return -4; }
}
BRIDGE_API void DriveDestroy(void* handle) noexcept { delete static_cast<Drive*>(handle); }
