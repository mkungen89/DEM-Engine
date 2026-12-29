@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0.." || exit /b 1
set "OUT=%CD%\build-deme-ue"
set "DEST=%CD%\Unreal\DEMLab\Plugins\DEMEBridge\Binaries\Win64"
where nvcc >nul 2>nul || goto tools
where cl >nul 2>nul || goto tools
where cmake >nul 2>nul || goto tools
where ninja >nul 2>nul || goto tools
cmake -S . -B "%OUT%" -G Ninja -DCMAKE_BUILD_TYPE=Release -DDEME_BUILD_DEMOS=ON -DDEME_BUILD_UE_SOLVER=ON -DDEME_BUILD_UE_CAPTURE=ON || goto fail
cmake --build "%OUT%" --target sync_kernels || goto fail
cmake --build "%OUT%" --target DemeSolver SolverPour DEMdemo_UECapture --parallel 2 || goto fail
"%OUT%\src\demo\SolverPour.exe" --check || goto fail
if not exist "%DEST%" mkdir "%DEST%"
copy /Y "%OUT%\src\demo\DEMERuntimeDataHelper.dll" "%DEST%\" || goto fail
copy /Y "%OUT%\src\demo\DemeSolver.dll" "%DEST%\" || goto fail
copy /Y "%OUT%\src\demo\SolverPour.exe" "%DEST%\" || goto fail
echo Built native DEMSolver. Keep the build folder and the source tree in place.
echo Use Start_DEMLab.cmd Solver from this developer prompt.
popd
exit /b 0
:tools
echo Use a Visual Studio x64 Native Tools Command Prompt with CUDA, CMake and Ninja on PATH.
:fail
popd
pause
exit /b 1
