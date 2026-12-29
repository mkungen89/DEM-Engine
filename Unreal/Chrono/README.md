# Native coupling and comparison

Use an x64 Visual Studio developer prompt in Unreal with CMake, Ninja, Git and Eigen 3.4. Set EIGEN3_INCLUDE_DIR to the folder containing Eigen/Core. Build_Chrono.cmd checks out mkungen89/chrono at ff9480b8a1178cc5824a3ea77e56e810bac704f5 into a separate build directory. Use a short local checkout path.

- Build_Chrono.cmd Core builds the CPU ChSystemNSC shaft drive and runs a torque/velocity test. The drive is intended for external controllers. The standalone tray follows a prescribed speed.
- Build_Chrono.cmd CUDA or Build_Chrono.cmd HIP additionally builds Chrono::DEM, checks the selected backend and runs a plate experiment. Requires the matching GPU, driver and compiler. A working CMake HIP language toolchain is required for Chrono HIP, independent of the smaller hipcc build. Windows HIP support depends on that toolchain. Use a separate output plugin per variant. Do not mix Chrono DLLs from different builds.
- Start_DEMLab.cmd ChronoDEM selects the Chrono GPU plane instead of the portable tray. Rebuild all native libraries when updating the plugin. The loader requires DemeResistance.
- Build_GPU.cmd CUDA sm_86 or Build_GPU.cmd HIP gfx1100 tests the portable kernel on a matching GPU. Use your actual architecture.
- Compare.cmd DemeChrono.dll DemeCuda.dll runs CPU first and one new process per requested DLL. Substitute DemeHip.dll or DemeSolver.dll as appropriate. Pass only built libraries. Missing libraries, invalid frames and no measured contact fail the check. The benchmark never substitutes CPU for another mode.

Each solver sees 288 equal spheres of 1 kg, radius 62 mm and the same prescribed blade trajectory for 8 simulated seconds. Timings are wall-clock per batch of 1/60 s including host readback, excluding initialization. Initial seed and outer sample times match. Contact laws, internal steps and wall models differ. The portable solver reports average normal impulse per second over the batch. The full solvers sample the last reaction. Do not compare their force peaks as identical measurements.

Chrono DEM uses multi-step tangential friction and a movable plane. Coefficients are test values, not calibrated soil. Its per-particle readback is for small experiments. DEMSolver is the separate full CUDA-only DEM-Engine solver. The portable O(N^2) path approximates normal contact and damps floor motion. Select exactly one particle solver per tray. Native libraries can have fatal runtime errors outside the C ABI, so run Compare before loading a new GPU backend in the editor.
