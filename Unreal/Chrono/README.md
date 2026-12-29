# Native coupling and comparison

Use an x64 Visual Studio developer prompt in Unreal with CMake, Ninja, Git and Eigen 3.4. Set EIGEN3_INCLUDE_DIR to the folder containing Eigen/Core. Build_Chrono.cmd checks out mkungen89/chrono at ff9480b8a1178cc5824a3ea77e56e810bac704f5 into a separate build directory. Use a short local checkout path.

- Build_Chrono.cmd Core builds the CPU ChSystemNSC shaft drive and runs a torque/velocity test. The drive is intended for external controllers. The standalone tray follows a prescribed speed.
- Build_Chrono.cmd CUDA or Build_Chrono.cmd HIP gfx1201 also builds Chrono::DEM with the selected backend, tests a mesh pour and runs the plate experiment. gfx1201 targets the Radeon RX 9070 XT. Substitute your actual AMD target for other cards. Each build requires its matching GPU, driver and compiler. Keep only one Chrono variant in a plugin directory and rebuild all its DLLs together.
- On AMD the Windows build uses hipcc directly for the two upstream GPU translation units and MSVC for the host. Set HIP_PATH to the HIP SDK root. Install compatible hipCUB, rocPRIM and rocThrust headers under its include directory or set HIP_PRIMITIVES_INCLUDE to a shared include root containing hipcub, rocprim and thrust. This experimental Windows build needs validation on your device.
- Build_Solver.cmd uses the full DEM-Engine solver on NVIDIA with CUDA. Keep the build tree available for runtime kernel compilation. Run from the same x64 developer prompt.
- Start_DEMLab.cmd ChronoDEM selects the Chrono GPU plane instead of the portable tray. Rebuild all native libraries when updating the plugin. The loader requires DemeResistance.
- Build_GPU.cmd CUDA sm_86 or Build_GPU.cmd HIP gfx1201 tests the portable kernel on a matching GPU. Use your actual architecture.
- Compare.cmd DemeChrono.dll DemeCuda.dll runs CPU first and one new process per requested DLL. Substitute DemeHip.dll or DemeSolver.dll as appropriate. Pass only built libraries. Missing libraries, invalid frames and no measured contact fail the check. The benchmark never substitutes CPU for another mode.

Each solver sees 288 equal spheres of 1 kg, radius 62 mm and the same prescribed blade trajectory for 8 simulated seconds. Timings are wall-clock per batch of 1/60 s including host readback, excluding initialization. Initial seed and outer sample times match. Contact laws, internal steps and wall models differ. The portable solver reports average normal impulse per second over the batch. The full solvers sample the last reaction. Do not compare their force peaks as identical measurements.

Chrono DEM uses multi-step tangential friction and a movable plane. Coefficients are test values, not calibrated soil. Its per-particle readback is for small experiments. DEMSolver is the separate full CUDA-only DEM-Engine solver. The portable O(N^2) path approximates normal contact and damps floor motion. Select exactly one particle solver per tray. Native libraries can have fatal runtime errors outside the C ABI, so run Compare before loading a new GPU backend in the editor.

## Terrain excavation and release for Win64

ChronoPour.exe runs the full Chrono::DEM sphere and mesh simulation with multi-step friction and rolling resistance. SolverPour.exe runs the full CUDA DEMSolver with static terrain and two prescribed tool meshes. These executables are separate from the tray DLLs. Neither worker substitutes another engine. Run either executable with --check to sweep a 147-grain bed, measure the tooth reaction, lift a nonempty load, drop those same centres over a raised surface and run the original 96-grain settling test. The build scripts require the hardware test to succeed.

For each operation create a fresh working directory, write one DemePour::Job from the public DemePour.h header to pour.bin, then launch the worker in that directory with no arguments. Use SI units, local Z up, row-major heights with X fastest and the same cell diagonal as Job::Surface. The worker starts separated spheres in a bounded window. Up to 768 equal grains of 0.03 to 1 kg, a 97 by 97 height grid and 3 simulated seconds are supported. The walls limit lateral travel. Coefficients and particle sizes are experimental.

Consume 1.frame, 2.frame and subsequent files in order as fixed-size DemePour::Frame records at 30 samples per simulated second. The step size is 1/14400 s. Validate the job, expected engine, frame number and count. Only a final sample with a successful process exit may be deposited. Reject stale terrain and never credit an incomplete release. Remove the directory after the process exits. Per-release startup, JIT compilation and readback can be slow. This interface is for development on a trusted local machine.

### Bucket cycle

Rebuild the workers and client together. Protocol 0x44504703 rejects older job and frame layouts.

- Stage::Dig starts with a local granular bed on the supplied excavated floor. Place the origin at the cut centre and set z to the floor elevation. A 51 cm wide bucket sweeps 70 cm in local negative X, then rises and holds. Five inclined teeth form an independent mesh so Frame::toothN measures only their sampled reaction. The shell and teeth move at 960 Hz. Use Job::Tool to display exactly the same motion at frame boundaries.
- Keep the bed mass reserved for the whole 84-frame operation. Reject missing contact, an incomplete stroke or a stale surface. Classify settled centres with Job::Inside and retain their offsets from the final tool pose. Rasterize the remaining mass once as spill. An empty bucket is a possible physical outcome.
- Stage::Unload uses the retained centres in cargo with the original mass per grain. The gate opens at the requested position. Stage::Pour remains available for regular seeded releases. Travel between operations is rigid. The solver has no articulated arm or hydraulic controller.

The hardware check requires actual particle motion and nonzero tooth reaction. Native CPU protocol tests check geometry and message validation separately. The Windows builds and hardware checks must be run on the target machine.

### Interactive hydraulic arm

Stage::Manual keeps the same granular scene alive until the load has left the bucket. Set the initial joint state in Job::arm and the grid datum consistently in metres. Job::z is the excavated floor elevation. A 95 by 95 patch at 5 cm spacing leaves room for a swing. Check Job::Valid before launching. Rebuild clients and workers together.

1. Publish one DemeArm::Input as N.input by renaming a closed temporary file. Use the job protocol version, tick N beginning at 1 and four signed valves in [-1,1] for swing, boom, stick and curl. Set finish to 0 during play. Do not send poses.
2. Wait for N.frame, validate it and display the returned arm and particle centres. The worker consumes its input file. Delete processed frames on the client. A pending sample blocks the next input. Cancellation must stop the worker and restore the reserved ground.
3. Set finish to 1 after unloading. Keep sending commands until the final frame. Settlement requires a clear tool and still grains. Require a clean process exit and measured tooth contact before transferring mass. Stop after at most 18,000 control ticks. The worker times out after five minutes without input.

The hydraulic model integrates at 960 Hz, with 15 DEM integration steps per load sample. Both mesh wrenches are resolved about the moving tool origin in world coordinates. A Jacobian transpose maps the measured force and moment onto the four joints. The model uses signed differential pressure, shared metered flow, effective bulk modulus, gravity, reflected inertia, damping, joint limits and a 21 MPa relief setting. A compliant substrate supports the tool under the loose bed. Parameters are development approximations. No external force-feedback device is driven.

The arm_feedback CTest checks the wrench projection by finite differences, neutral hold, load-dependent speed, relief, command validation and 120 file exchanges with synthetic reactions. Run the interactive client on the actual device to test the GPU feedback loop. Worker codes 12 through 15 indicate missing or invalid input, a failed contact sample, invalid linkage state or session length exceeded.
