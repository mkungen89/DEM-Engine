@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
cmake -S Native -B build-compare -G Ninja -DDEME_BACKEND=CPU -DCMAKE_BUILD_TYPE=Release || goto fail
cmake --build build-compare --target Compare || goto fail
build-compare\Compare.exe || goto fail
:again
if "%~1"=="" goto done
build-compare\Compare.exe "%CD%\DEMLab\Plugins\DEMEBridge\Binaries\Win64\%~1" || goto fail
shift
goto again
:done
popd
exit /b 0
:fail
popd
exit /b 1
