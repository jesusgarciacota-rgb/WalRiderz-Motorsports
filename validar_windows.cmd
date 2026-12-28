@echo off
setlocal
pushd "%~dp0" || exit /b 1
where cl >nul 2>nul || (echo Falta MSVC: abre x64 Native Tools Command Prompt for VS.& exit /b 1)
where fxc >nul 2>nul || (echo Falta fxc.exe del Windows SDK.& exit /b 1)
for %%T in (vehicle track camera suspension tire) do (
    cl /nologo /std:c++17 /EHsc /O2 /MT /W4 %%T_test.cpp /Fe:%%T_test.exe || exit /b 1
)
vehicle_test.exe || exit /b 1
track_test.exe || exit /b 1
suspension_test.exe || exit /b 1
tire_test.exe || exit /b 1
camera_test.exe referencia_windows.csv || exit /b 1
call build_native.cmd || exit /b 1
if exist qa_d3d11.txt move /Y qa_d3d11.txt qa_d3d11_anterior.txt >nul || exit /b 1
if "%WALRIDERZ_QA_WARP%"=="1" (
    start "" /wait WalRiderzMotorsportsLab.exe --qa-smoke --qa-warp
) else (
    start "" /wait WalRiderzMotorsportsLab.exe --qa-smoke
)
if errorlevel 1 (if exist qa_d3d11.txt type qa_d3d11.txt& exit /b 1)
if not exist qa_d3d11.txt exit /b 1
findstr /B /C:"PASS:" qa_d3d11.txt || exit /b 1
echo Pendiente: lista interactiva de teclado, ventana y camara.
popd
