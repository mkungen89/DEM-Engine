// SPDX-License-Identifier: BSD-3-Clause
#if defined(DEME_USE_HIP)
    #include <hip/hip_runtime.h>
    #define DEME_API(name) hip##name
#else
    #include <cuda_runtime.h>
    #define DEME_API(name) cuda##name
#endif
#include "DemeParticles.h"
#include <new>
#if defined(_WIN32)
    #define DEME_EXPORT extern "C" __declspec(dllexport)
#else
    #define DEME_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {
using namespace DemeLab;

struct Context {
    Grain* front = nullptr;
    Grain* back = nullptr;
    DEME_API(Stream_t) stream = nullptr;
};

// One particle per thread, with separate read/write arrays to preserve simultaneous integration.
__global__ void AdvanceKernel(const Grain* from, Grain* to, float blade, float speed) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < Count)
        to[i] = Integrate(from, i, blade, speed);
}
}  // namespace

// The DLL owns every allocation and releases even a partially initialized context.
DEME_EXPORT void DemeDestroy(void* handle) {
    auto* c = static_cast<Context*>(handle);
    if (!c)
        return;
    if (c->stream) {
        (void)DEME_API(StreamSynchronize)(c->stream);
        (void)DEME_API(StreamDestroy)(c->stream);
    }
    if (c->front)
        (void)DEME_API(Free)(c->front);
    if (c->back)
        (void)DEME_API(Free)(c->back);
    delete c;
}

// Reject stale binaries before accepting any caller memory.
DEME_EXPORT void* DemeCreate(int abi, int count, int stride) {
    using namespace DemeLab;
    if (abi != Abi || count != Count || stride != sizeof(Grain))
        return nullptr;
    auto* c = new (std::nothrow) Context;
    if (!c || DEME_API(StreamCreateWithFlags)(&c->stream, DEME_API(StreamNonBlocking)) != DEME_API(Success) ||
        DEME_API(Malloc)(reinterpret_cast<void**>(&c->front), sizeof(Grain) * Count) != DEME_API(Success) ||
        DEME_API(Malloc)(reinterpret_cast<void**>(&c->back), sizeof(Grain) * Count) != DEME_API(Success)) {
        DemeDestroy(c);
        return nullptr;
    }
    return c;
}

// One upload and one readback per frame. Always drain the private stream before returning caller buffers.
DEME_EXPORT int DemeAdvance(void* handle, const DemeLab::Grain* input, DemeLab::Grain* output, int steps, float blade,
                            float speed) {
    using namespace DemeLab;
    auto* c = static_cast<Context*>(handle);
    if (!c || !input || !output || input == output || steps < 1 || steps > MaxSteps ||
        !(blade >= Start - 0.001f && blade <= Stop + 0.001f && fabsf(speed) <= Speed + 0.001f))
        return -1;
    constexpr int block = 128;
    constexpr auto bytes = sizeof(Grain) * Count;
    auto status = DEME_API(MemcpyAsync)(c->front, input, bytes, DEME_API(MemcpyHostToDevice), c->stream);
    for (int step = 1; step <= steps && status == DEME_API(Success); ++step) {
        AdvanceKernel<<<(Count + block - 1) / block, block, 0, c->stream>>>(
            c->front, c->back, blade + speed * (step * Dt), speed);
        status = DEME_API(GetLastError)();
        Grain* last = c->front;
        c->front = c->back;
        c->back = last;
    }
    if (status == DEME_API(Success))
        status = DEME_API(MemcpyAsync)(output, c->front, bytes, DEME_API(MemcpyDeviceToHost), c->stream);
    const auto sync = DEME_API(StreamSynchronize)(c->stream);
    return static_cast<int>(status == DEME_API(Success) ? sync : status);
}
