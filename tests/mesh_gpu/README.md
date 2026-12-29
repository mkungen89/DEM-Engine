# CUDA and HIP mesh tests

This standalone target builds the five existing kernels in
`src/algorithms/DEMMeshDeformation.cu` for one GPU backend at a time.
It covers finite input validation, vertex updates, triangle assembly,
mesh bounds and patch centers. Only this part of DEM-Engine has a HIP path.
The main solver still needs CUDA, CUB, NVRTC and Jitify. Its default build is unchanged.

## Build and run

Use CMake 3.18 or newer and a C++17 host compiler supported by your GPU toolkit.
On Windows, start in a Visual Studio developer shell with the selected toolkit on PATH.
Run the commands from the repository root. Set the architecture to your card's target.
The HIP build calls hipcc directly and does not require the CUDA toolkit.

### NVIDIA example

```sh
cmake -S tests/mesh_gpu -B build/mesh-cuda -DDEME_MESH_BACKEND=CUDA -DDEME_MESH_ARCH=sm_86
cmake --build build/mesh-cuda --config Release
cd build/mesh-cuda
ctest -C Release --output-on-failure
```

### AMD example

```sh
cmake -S tests/mesh_gpu -B build/mesh-hip -DDEME_MESH_BACKEND=HIP -DDEME_MESH_ARCH=gfx1100
cmake --build build/mesh-hip --config Release
cd build/mesh-hip
ctest -C Release --output-on-failure
```

## Interpreting the results

* `mesh_host` checks the shared patch-center math against analytic results using the selected toolkit's types.
  Run just this test with `ctest -C Release -R "^mesh_host$" --output-on-failure` in the build directory.
  The host test still requires the selected toolchain to build.
* `mesh_device` requires a working GPU and driver. It checks the same expected geometry on either backend,
  including a 129-element update spanning two blocks, a shared vertex, empty and single patches,
  and overflow during a proposed update. Missing hardware fails this test.
* A pass on one GPU does not establish parity. Run both builds on their corresponding hardware.
  These tests do not measure solver performance or simulate digging.

## Scope of the first port

The HIP build defines `DEME_MESH_USE_HIP` for the whole test target. Do not mix CUDA and HIP objects
in a single mesh build. The CUDA path preserves the original stream type and solver error reporting.
The isolated HIP path reports launch failures via exceptions until the logger supports both runtimes.

The next work is to test both backends on hardware, then port the memory and stream management,
CUB operations, runtime-compiled kernels and worker synchronization. The full solver will also need
a HIP build configuration before an AMD application can use it.
