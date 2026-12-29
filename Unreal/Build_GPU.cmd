@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
if /i "%~1"=="CUDA" goto cuda
if /i "%~1"=="HIP" goto hip
echo Usage: Build_GPU.cmd CUDA sm_86   or   Build_GPU.cmd HIP gfx1100
goto fail
:cuda
set "MODE=CUDA"
goto build
:hip
set "MODE=HIP"
:build
if "%~2"=="" goto arch
set "ARCH=%~2"
set ARCH| findstr /r /x "ARCH=[a-zA-Z0-9_][a-zA-Z0-9_]*" >nul || goto arch
set "OUT=build-%MODE%-%ARCH%"
where cl >nul 2>nul || goto tools
where cmake >nul 2>nul || goto tools
cmake -S Native -B "%OUT%" -G "NMake Makefiles" -DCMAKE_BUILD_TYPE=Release -DDEME_BACKEND=%MODE% -DDEME_ARCH=%ARCH% || goto fail
cmake --build "%OUT%" || goto fail
ctest --test-dir "%OUT%" --output-on-failure || goto fail
cmake --install "%OUT%" --prefix "%CD%\DEMLab\Plugins\DEMEBridge" || goto fail
echo GPU test passed. Launch with Start_DEMLab.cmd %MODE%
popd
exit /b 0
:arch
echo Specify the GPU architecture, e.g. sm_86 or gfx1100.
goto fail
:tools
echo Use a Visual Studio x64 Native Tools Command Prompt with CMake and your GPU toolkit on PATH.
:fail
popd
pause
exit /b 1
