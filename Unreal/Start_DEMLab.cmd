@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
set "MODE=CPU"
if "%~1"=="" goto locate
for %%M in (CPU CUDA HIP Solver ChronoDEM Recording Editor Package) do if /i "%~1"=="%%M" (
    set "MODE=%%M"
    goto locate
)
echo Usage: Start_DEMLab.cmd [CPU^|CUDA^|HIP^|Solver^|ChronoDEM^|Recording^|Editor^|Package]
goto fail

:locate
if defined UE_ROOT goto check
set "UE_ROOT=%ProgramFiles%\Epic Games\UE_5.9"
if exist "%UE_ROOT%\Engine\Build\BatchFiles\Build.bat" goto check
for /f "tokens=2,*" %%A in ('reg query "HKLM\SOFTWARE\EpicGames\Unreal Engine\5.9" /v InstalledDirectory 2^>nul') do set "UE_ROOT=%%B"
:check
set "BUILD=%UE_ROOT%\Engine\Build\BatchFiles\Build.bat"
set "EDITOR=%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor.exe"
set "PROJECT=%CD%\DEMLab\DEMLab.uproject"
if not exist "%BUILD%" goto missing
if not exist "%EDITOR%" goto missing
if not exist "%PROJECT%" goto missing
if not exist "DEMLab\Content" mkdir "DEMLab\Content"
if not exist "DEMLab\Saved" mkdir "DEMLab\Saved"
if /i "%MODE%"=="Package" goto package
echo Building DEMLabEditor for Unreal Engine 5.9...
call "%BUILD%" DEMLabEditor Win64 Development -Project="%PROJECT%" -WaitMutex -NoHotReloadFromIDE > "%CD%\DEMLab\Saved\DEMLab-build.log" 2>&1
if errorlevel 1 goto buildfailed
if /i "%MODE%"=="Editor" (
    start "" "%EDITOR%" "%PROJECT%" -log
) else (
    start "" "%EDITOR%" "%PROJECT%" -game -windowed -ResX=1280 -ResY=800 -DemeBackend=%MODE% -log
)
if errorlevel 1 goto fail
popd
exit /b 0

:package
set "OUT=%CD%\build-package-%RANDOM%-%RANDOM%"
if exist "%OUT%" goto fail
call "%UE_ROOT%\Engine\Build\BatchFiles\RunUAT.bat" BuildPlugin -Plugin="%CD%\DEMLab\Plugins\DEMEBridge\DEMEBridge.uplugin" -Package="%OUT%" -TargetPlatforms=Win64
if errorlevel 1 goto fail
echo Plugin package: "%OUT%"
popd
exit /b 0

:missing
echo Cannot find UE 5.9 or DEMLab. Extract the complete ZIP first.
echo Set UE_ROOT to your engine folder, e.g. set "UE_ROOT=D:\Epic Games\UE_5.9"
goto fail
:buildfailed
type "%CD%\DEMLab\Saved\DEMLab-build.log"
echo Build failed. See DEMLab\Saved\DEMLab-build.log
:fail
popd
pause
exit /b 1
