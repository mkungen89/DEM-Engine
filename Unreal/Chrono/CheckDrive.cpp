// SPDX-License-Identifier: BSD-3-Clause
#include "DemeDrive.h"
extern "C" void* DriveCreate(int,double,double,double) noexcept;
extern "C" int DriveStep(void*,double,double,double*) noexcept;
extern "C" void DriveDestroy(void*) noexcept;
int main() {
    void* drive = DriveCreate(DemeDrive::Version, 650., .3, .48);
    if (!drive) return 1;
    double v = 0;
    bool ok = DriveStep(drive, 650., .01, &v) == 0 && std::fabs(v - .01) < 1.e-6;
    ok = ok && DriveStep(drive, -650., .01, &v) == 0 && std::fabs(v) < 1.e-6;
    ok = ok && DriveStep(drive, 1., 0., &v) != 0;
    DriveDestroy(drive);
    return ok ? 0 : 2;
}
