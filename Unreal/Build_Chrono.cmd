@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
set "PIN=ff9480b8a1178cc5824a3ea77e56e810bac704f5"
set "MODE=Core"
set "DEM=OFF"
set "GPU=AUTO"
set "TARGET=Chrono_core"
set "NATIVE_DEM=OFF"
set "VENDOR=NONE"
set "DIRECT=OFF"
set "ARCH="
if "%~1"=="" goto configure
if /I "%~1"=="Core" goto configure
for %%A in (CUDA HIP) do if /i "%~1"=="%%A" (
    set "MODE=%%A"
    set "GPU=%%A"
    set "DEM=ON"
    if "%%A"=="CUDA" (
        set "TARGET=Chrono_dem"
        set "NATIVE_DEM=ON"
        set "VENDOR=NVIDIA"
    ) else (
        set "DIRECT=ON"
        set "ARCH=%~2"
    )
    goto configure
)
echo Usage: Build_Chrono.cmd [Core^|CUDA^|HIP gfx1100]
goto fail
:configure
if "%DIRECT%"=="ON" (
    set ARCH| findstr /r /x "ARCH=gfx[0-9a-f][0-9a-f]*" >nul || goto fail
)
where cl >nul 2>nul || goto fail
where ninja >nul 2>nul || goto fail
where git >nul 2>nul || goto fail
if not exist "%EIGEN3_INCLUDE_DIR%\Eigen\Core" (
    echo Set EIGEN3_INCLUDE_DIR to the Eigen 3.4 include directory containing Eigen\Core.
    goto fail
)
set "SRC=%CD%\build-chrono-source"
if exist "%SRC%\.git" goto verify
git clone --filter=blob:none --no-checkout https://github.com/mkungen89/chrono.git "%SRC%" || goto fail
git -C "%SRC%" checkout --detach "%PIN%" || goto fail
:verify
git -C "%SRC%" rev-parse HEAD | findstr /x "%PIN%" >nul || goto fail
git -C "%SRC%" diff --quiet HEAD -- || goto fail
set "OUT=%CD%\build-chrono-%MODE%"
set "BRIDGE=%CD%\build-adapter-%MODE%"
set "PLUGIN=%CD%\DEMLab\Plugins\DEMEBridge"
cmake -S "%SRC%" -B "%OUT%" -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF -DBUILD_TESTING=OFF -DCH_ENABLE_MODULE_VEHICLE=OFF -DCH_ENABLE_MODULE_DEM=%NATIVE_DEM% -DCHRONO_GPU_VENDOR=%VENDOR% -DCHRONO_GPU_BACKEND=%GPU% -DEIGEN3_INCLUDE_DIR="%EIGEN3_INCLUDE_DIR%" || goto fail
cmake --build "%OUT%" --target %TARGET% --parallel 3 || goto fail
cmake -S Chrono -B "%BRIDGE%" -G Ninja -DCMAKE_BUILD_TYPE=Release -DChrono_DIR="%OUT%\cmake" -DWITH_DEM=%DEM% -DWIN_HIPCC=%DIRECT% -DHIP_ARCH=%ARCH% -DCHRONO_SRC:PATH="%SRC%" -DCHRONO_BUILD:PATH="%OUT%" -DEXPECT_GPU=%GPU% -DEIGEN3_INCLUDE_DIR="%EIGEN3_INCLUDE_DIR%" || goto fail
cmake --build "%BRIDGE%" --parallel 2 || goto fail
ctest --test-dir "%BRIDGE%" --output-on-failure || goto fail
cmake --install "%BRIDGE%" --prefix "%PLUGIN%" || goto fail
if "%DEM%"=="ON" call Compare.cmd DemeChrono.dll
if errorlevel 1 goto fail
echo Chrono %MODE% build and check passed.
popd
exit /b 0
:fail
echo Chrono build or validation failed. See the first error above.
popd
exit /b 1
