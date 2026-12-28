@echo off
setlocal
pushd "%~dp0"
fxc /nologo /WX /O3 /T vs_5_0 /E vsMain /Vn g_vs /Fh prototype_vs.h prototype.hlsl || exit /b 1
fxc /nologo /WX /O3 /T ps_5_0 /E psMain /Vn g_ps /Fh prototype_ps.h prototype.hlsl || exit /b 1
cl /nologo /std:c++17 /EHsc /O2 /MT /W4 /DUNICODE /D_UNICODE native.cpp /link /SUBSYSTEM:WINDOWS /OUT:WalRiderzMotorsportsLab.exe d3d11.lib dxgi.lib user32.lib || exit /b 1
popd
