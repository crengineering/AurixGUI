@echo off
setlocal

set MSYS2=C:\msys64\ucrt64\bin
set CMAKE=%MSYS2%\cmake.exe
set NINJA=%MSYS2%\ninja.exe
set BUILD_DIR=%~dp0build

if not exist "%CMAKE%" (
    echo ERROR: cmake not found at %CMAKE%
    echo Run in MSYS2 UCRT64: pacman -S mingw-w64-ucrt-x86_64-cmake
    exit /b 1
)
if not exist "%NINJA%" (
    echo ERROR: ninja not found at %NINJA%
    echo Run in MSYS2 UCRT64: pacman -S mingw-w64-ucrt-x86_64-ninja
    exit /b 1
)

if not exist "%BUILD_DIR%" mkdir "%BUILD_DIR%"

echo [1/11] Configuring...
"%CMAKE%" -S "%~dp0." -B "%BUILD_DIR%" -G Ninja ^
    -DCMAKE_MAKE_PROGRAM="%NINJA%" ^
    -DCMAKE_PREFIX_PATH=C:\msys64\ucrt64 ^
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
if %ERRORLEVEL% neq 0 ( echo Configure failed. & exit /b %ERRORLEVEL% )

echo [2/11] Building...
"%CMAKE%" --build "%BUILD_DIR%"
if %ERRORLEVEL% neq 0 ( echo Build failed. & exit /b %ERRORLEVEL% )

echo [3/11] Attitude handedness self-check (SWE1-GUI-001 evidence, headless)...
"%CMAKE%" --build "%BUILD_DIR%" --target attitude_selfcheck
if %ERRORLEVEL% neq 0 ( echo Attitude self-check build failed. & exit /b %ERRORLEVEL% )
"%BUILD_DIR%\attitude_selfcheck.exe"
if %ERRORLEVEL% neq 0 ( echo Attitude self-check FAILED - handedness math regression. & exit /b %ERRORLEVEL% )

echo [4/11] Position panel self-check (SWE1-GUI-006/-007/-008 evidence, headless)...
"%CMAKE%" --build "%BUILD_DIR%" --target position_selfcheck
if %ERRORLEVEL% neq 0 ( echo Position self-check build failed. & exit /b %ERRORLEVEL% )
"%BUILD_DIR%\position_selfcheck.exe"
if %ERRORLEVEL% neq 0 ( echo Position self-check FAILED - position math regression. & exit /b %ERRORLEVEL% )

echo [5/11] Diagnostics word-grouping self-check (headless)...
"%CMAKE%" --build "%BUILD_DIR%" --target diag_selfcheck
if %ERRORLEVEL% neq 0 ( echo Diagnostics self-check build failed. & exit /b %ERRORLEVEL% )
"%BUILD_DIR%\diag_selfcheck.exe"
if %ERRORLEVEL% neq 0 ( echo Diagnostics self-check FAILED - word-grouping regression. & exit /b %ERRORLEVEL% )

echo [6/11] Motors slider-mapping self-check (headless)...
"%CMAKE%" --build "%BUILD_DIR%" --target motor_selfcheck
if %ERRORLEVEL% neq 0 ( echo Motor self-check build failed. & exit /b %ERRORLEVEL% )
"%BUILD_DIR%\motor_selfcheck.exe"
if %ERRORLEVEL% neq 0 ( echo Motor self-check FAILED - slider/DShot mapping regression. & exit /b %ERRORLEVEL% )

echo [7/11] Motors tab safety self-check (widget level, offscreen)...
"%CMAKE%" --build "%BUILD_DIR%" --target motor_view_selfcheck
if %ERRORLEVEL% neq 0 ( echo Motor view self-check build failed. & exit /b %ERRORLEVEL% )
"%BUILD_DIR%\motor_view_selfcheck.exe"
if %ERRORLEVEL% neq 0 ( echo Motor view self-check FAILED - Motors tab safety regression. & exit /b %ERRORLEVEL% )

echo [8/11] XCP queue + motor read-back parser self-check (headless)...
"%CMAKE%" --build "%BUILD_DIR%" --target xcp_queue_selfcheck
if %ERRORLEVEL% neq 0 ( echo XCP queue self-check build failed. & exit /b %ERRORLEVEL% )
"%BUILD_DIR%\xcp_queue_selfcheck.exe"
if %ERRORLEVEL% neq 0 ( echo XCP queue self-check FAILED - transport queue regression. & exit /b %ERRORLEVEL% )

echo [9/11] Controller panel logic self-check (headless)...
"%CMAKE%" --build "%BUILD_DIR%" --target ctrl_selfcheck
if %ERRORLEVEL% neq 0 ( echo Controller self-check build failed. & exit /b %ERRORLEVEL% )
"%BUILD_DIR%\ctrl_selfcheck.exe"
if %ERRORLEVEL% neq 0 ( echo Controller self-check FAILED - read-back window / gate regression. & exit /b %ERRORLEVEL% )

echo [10/11] Controller panel self-check (widget level, offscreen)...
"%CMAKE%" --build "%BUILD_DIR%" --target ctrl_view_selfcheck
if %ERRORLEVEL% neq 0 ( echo Controller view self-check build failed. & exit /b %ERRORLEVEL% )
"%BUILD_DIR%\ctrl_view_selfcheck.exe"
if %ERRORLEVEL% neq 0 ( echo Controller view self-check FAILED - controller panel regression. & exit /b %ERRORLEVEL% )

echo [11/11] DAQ stream self-check (display throttle, tick time base, gap detector; headless)...
"%CMAKE%" --build "%BUILD_DIR%" --target daq_selfcheck
if %ERRORLEVEL% neq 0 ( echo DAQ self-check build failed. & exit /b %ERRORLEVEL% )
"%BUILD_DIR%\daq_selfcheck.exe"
if %ERRORLEVEL% neq 0 ( echo DAQ self-check FAILED - throttle / time base / gap detector regression. & exit /b %ERRORLEVEL% )

echo.
echo Build successful: %BUILD_DIR%\SerialMonitor.exe
