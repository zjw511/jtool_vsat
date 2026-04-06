@echo off
setlocal

set REPO_ROOT=%~dp0..
set VSDEVCMD=C:\Program Files\Microsoft Visual Studio\18\Community\Common7\Tools\VsDevCmd.bat

if not exist "%VSDEVCMD%" (
    echo [build] VsDevCmd.bat not found: %VSDEVCMD%
    exit /b 1
)

if not exist "%REPO_ROOT%\build" mkdir "%REPO_ROOT%\build"

call "%VSDEVCMD%" -arch=x64 >nul
if errorlevel 1 (
    echo [build] Failed to initialize MSVC environment.
    exit /b 1
)

echo [build] Building vsat_cli.exe
cl /nologo /std:c++17 /EHsc /W4 /I "%REPO_ROOT%\include" /Fo"%REPO_ROOT%\build\\" ^
    "%REPO_ROOT%\src\app\main.cpp" ^
    "%REPO_ROOT%\src\core\preprocessor.cpp" ^
    "%REPO_ROOT%\src\core\carrier_detector.cpp" ^
    "%REPO_ROOT%\src\core\parameter_estimator.cpp" ^
    "%REPO_ROOT%\src\core\modulation_feature_extractor.cpp" ^
    "%REPO_ROOT%\src\core\iq_synchronizer.cpp" ^
    "%REPO_ROOT%\src\core\iq_file_io.cpp" ^
    "%REPO_ROOT%\src\core\frame_synchronizer.cpp" ^
    "%REPO_ROOT%\src\core\frame_parser.cpp" ^
    "%REPO_ROOT%\src\core\final_decoder.cpp" ^
    "%REPO_ROOT%\src\core\gnss_navigation_solver.cpp" ^
    "%REPO_ROOT%\src\core\plugin_runtime.cpp" ^
    "%REPO_ROOT%\src\core\scan_tracker.cpp" ^
    "%REPO_ROOT%\src\core\constellation_feature_extractor.cpp" ^
    "%REPO_ROOT%\src\core\modulation_classifier.cpp" ^
    "%REPO_ROOT%\src\core\demodulator.cpp" ^
    "%REPO_ROOT%\src\core\emitter_identifier.cpp" ^
    "%REPO_ROOT%\src\core\protocol_parser.cpp" ^
    "%REPO_ROOT%\src\core\result_sorter.cpp" ^
    "%REPO_ROOT%\src\core\signal_catalog.cpp" ^
    "%REPO_ROOT%\src\core\pipeline.cpp" ^
    "%REPO_ROOT%\src\core\synthetic_signal.cpp" ^
    /Fe:"%REPO_ROOT%\build\vsat_cli.exe"
if errorlevel 1 exit /b 1

echo [build] Building vsat_smoke_test.exe
cl /nologo /std:c++17 /EHsc /W4 /I "%REPO_ROOT%\include" /Fo"%REPO_ROOT%\build\\" ^
    "%REPO_ROOT%\tests\smoke_test.cpp" ^
    "%REPO_ROOT%\src\core\preprocessor.cpp" ^
    "%REPO_ROOT%\src\core\carrier_detector.cpp" ^
    "%REPO_ROOT%\src\core\parameter_estimator.cpp" ^
    "%REPO_ROOT%\src\core\modulation_feature_extractor.cpp" ^
    "%REPO_ROOT%\src\core\iq_synchronizer.cpp" ^
    "%REPO_ROOT%\src\core\iq_file_io.cpp" ^
    "%REPO_ROOT%\src\core\frame_synchronizer.cpp" ^
    "%REPO_ROOT%\src\core\frame_parser.cpp" ^
    "%REPO_ROOT%\src\core\final_decoder.cpp" ^
    "%REPO_ROOT%\src\core\gnss_navigation_solver.cpp" ^
    "%REPO_ROOT%\src\core\plugin_runtime.cpp" ^
    "%REPO_ROOT%\src\core\scan_tracker.cpp" ^
    "%REPO_ROOT%\src\core\constellation_feature_extractor.cpp" ^
    "%REPO_ROOT%\src\core\modulation_classifier.cpp" ^
    "%REPO_ROOT%\src\core\demodulator.cpp" ^
    "%REPO_ROOT%\src\core\emitter_identifier.cpp" ^
    "%REPO_ROOT%\src\core\protocol_parser.cpp" ^
    "%REPO_ROOT%\src\core\result_sorter.cpp" ^
    "%REPO_ROOT%\src\core\signal_catalog.cpp" ^
    "%REPO_ROOT%\src\core\pipeline.cpp" ^
    "%REPO_ROOT%\src\core\synthetic_signal.cpp" ^
    /Fe:"%REPO_ROOT%\build\vsat_smoke_test.exe"
if errorlevel 1 exit /b 1

echo [build] Build completed.
exit /b 0
