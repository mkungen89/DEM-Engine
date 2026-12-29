// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "DemeParticles.h"
#include <cstring>

namespace DemeLab {
// Fixed-format binary interchange for the optional full DEMSolver recording. Little-endian, SI units, 60 Hz.
constexpr int Frames = 240;
constexpr int Hertz = 60;
constexpr char Signature[8] = {'D', 'E', 'M', 'E', '2', '8', '8', 1};
constexpr int FrameBytes = Count * 3 * sizeof(float);
constexpr int FileBytes = sizeof(Signature) + Frames * FrameBytes;

// Copy each triple rather than casting a byte array to a potentially misaligned host struct.
inline bool ReadFrame(const unsigned char* bytes, int size, int frame, Grain* out) {
    if (!bytes || !out || size != FileBytes || frame < 0 || frame >= Frames ||
        std::memcmp(bytes, Signature, sizeof(Signature)) != 0)
        return false;
    const auto* cursor = bytes + sizeof(Signature) + frame * FrameBytes;
    for (int i = 0; i < Count; ++i) {
        float p[3];
        std::memcpy(p, cursor, sizeof(p));
        out[i] = {p[0], p[1], p[2], 0.f, 0.f, 0.f};
        cursor += sizeof(p);
    }
    return Valid(out);
}
}  // namespace DemeLab
