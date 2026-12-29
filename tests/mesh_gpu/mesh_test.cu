// SPDX-License-Identifier: BSD-3-Clause
#include "algorithms/DEMMeshDeformation.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
// Analytic expectations keep host and device checks independent of the production reduction.
void ExpectNear(double actual, double expected, const char* field) {
    if (!std::isfinite(actual) || std::abs(actual - expected) > 1e-5)
        throw std::runtime_error(std::string(field) + ": expected " + std::to_string(expected) + ", got " +
                                 std::to_string(actual));
}

void ExpectPoint(float3 point, double x, double y, double z, const char* field) {
    ExpectNear(point.x, x, field);
    ExpectNear(point.y, y, field);
    ExpectNear(point.z, z, field);
}

// Check both winding directions, exact cancellation and the scale-dependent offset for a planar triangle.
void TestHost() {
    const auto a = make_float3(0, 0, 0);
    const auto b = make_float3(3, 0, 0);
    const auto c = make_float3(0, 3, 0);
    double sum[7] = {};
    deme::AccumulatePatchTriangle(sum, a, b, c);
    ExpectPoint(deme::FinishPatchCenter(sum, 1, 5, {}), 1, 1, -0.05, "planar");
    deme::AccumulatePatchTriangle(sum, a, c, b);
    ExpectPoint(deme::FinishPatchCenter(sum, 2, 5, {}), 1, 1, 0, "cancelled");
    ExpectPoint(deme::FinishPatchCenter(sum, 0, 5, {}), 0, 0, 0, "empty");
    double reversed[7] = {};
    deme::AccumulatePatchTriangle(reversed, a, c, b);
    ExpectPoint(deme::FinishPatchCenter(reversed, 1, 5, {}), 1, 1, 0.05, "reversed");
}

#ifndef DEME_MESH_HOST_ONLY
// Keep the runtime selection inside the fixture. The three production entry points use native streams.
#if defined(DEME_MESH_USE_HIP)
    #define MESH_API(name) hip##name
#else
    #define MESH_API(name) cuda##name
#endif

void Check(MESH_API(Error_t) result) {
    if (result != MESH_API(Success))
        throw std::runtime_error(MESH_API(GetErrorString)(result));
}

// One allocation holds the whole fixture. The final vertex and triangle cross a 128-thread block boundary.
struct Fixture {
    float3 input[129];
    float3 vertices[129];
    int3 faces[129];
    float3 a[129], b[129], c[129];
    size_t offsets[4], indices[129];
    float3 centers[3];
    double diagonal;
    unsigned int invalid;
};

struct DeviceFixture {
    Fixture* data = nullptr;
    deme::MeshStream stream = nullptr;

    ~DeviceFixture() {
        if (stream)
            (void)MESH_API(StreamDestroy)(stream);
        if (data)
            (void)MESH_API(Free)(data);
    }

    // Always observe asynchronous failures before comparing any output.
    void Read(Fixture& host) const {
        Check(MESH_API(StreamSynchronize)(stream));
        Check(MESH_API(Memcpy)(&host, data, sizeof(host), MESH_API(MemcpyDeviceToHost)));
    }
};

// Exercise the real asynchronous entry points on one device, including shared vertices and empty patches.
void TestDevice() {
    DeviceFixture device;
    Check(MESH_API(Malloc)(reinterpret_cast<void**>(&device.data), sizeof(Fixture)));
    Check(MESH_API(StreamCreate)(&device.stream));
    Fixture h{};
    auto* d = device.data;
    const auto stream = device.stream;
    h.input[1] = make_float3(3, 0, 0);
    h.input[128] = make_float3(0, 4, 0);
    for (size_t i = 0; i < 129; ++i) {
        h.faces[i] = make_int3(0, 1, 128);
        h.indices[i] = i;
    }
    h.offsets[1] = 128;
    h.offsets[2] = h.offsets[3] = 129;
    Check(MESH_API(Memcpy)(d, &h, sizeof(h), MESH_API(MemcpyHostToDevice)));
    deme::ValidateMeshVectors(d->input, nullptr, 129, &d->invalid, stream);
    deme::DeformMeshVertices(d->input, d->vertices, 129, false, d->faces, 129, d->a, d->b, d->c, stream);
    deme::RefreshMeshPatchCenters(d->offsets, d->indices, 3, d->a, d->b, d->c, d->centers, d->vertices, 129,
                                  &d->diagonal, {}, stream);
    device.Read(h);
    ExpectNear(h.invalid, 0, "finite inputs");
    ExpectNear(h.diagonal, 5, "diagonal");
    ExpectPoint(h.centers[0], 1, 4. / 3, -0.05, "reduction");
    ExpectPoint(h.centers[1], 1, 4. / 3, -0.05, "second patch");
    ExpectPoint(h.centers[2], 0, 0, 0, "empty patch");
    ExpectPoint(h.c[128], 0, 4, 0, "last corner");

    // Reuse the same input as a delta. Shared vertices must be updated once, regardless of face count.
    deme::DeformMeshVertices(d->input, d->vertices, 129, true, d->faces, 129, d->a, d->b, d->c, stream);
    deme::RefreshMeshPatchCenters(d->offsets, d->indices, 1, d->a, d->b, d->c, d->centers, d->vertices, 129,
                                  &d->diagonal, {}, stream);
    device.Read(h);
    ExpectPoint(h.b[0], 6, 0, 0, "shared vertex");
    ExpectPoint(h.c[128], 0, 8, 0, "increment");
    ExpectPoint(h.centers[0], 0, 0, 0, "single patch");

    // Two finite values can overflow when added. Validation must leave the stored geometry intact.
    h.input[128].x = h.vertices[128].x = std::numeric_limits<float>::max();
    Check(MESH_API(Memcpy)(d, &h, sizeof(h), MESH_API(MemcpyHostToDevice)));
    deme::ValidateMeshVectors(d->input, d->vertices, 129, &d->invalid, stream);
    device.Read(h);
    ExpectNear(h.invalid, 1, "overflow");
    ExpectNear(h.vertices[128].x, std::numeric_limits<float>::max(), "validation changed vertex");
}
#endif
}  // namespace

// Missing hardware must fail the GPU run rather than produce a host-only pass.
int main() {
    try {
        TestHost();
        std::puts("PASS: host patch geometry");
#ifndef DEME_MESH_HOST_ONLY
        TestDevice();
        std::puts("PASS: device mesh kernels");
#endif
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
