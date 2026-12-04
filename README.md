# ArmUI - ESP32-S3 Robotic Arm Host (Windows EXE)

Win32 + WinHTTP, single binary, no third-party deps.

## Control panel
- TCP/IP connect (default 192.168.1.100:80)
- 6x servo sliders (0-180), speed 1-100%, Home / Stop
- Operation log

## RAPID program panel (PSRAM)
- Editor + Upload / Run / Pause / Resume / Step / Stop
- Teach insert: POST /api/teach -> "MoveJ a1,...,a6, vS"
- 500ms polling /api/program/status (state / line / error / psram)

Supported instructions:
MoveJ, WaitTime, SetDO, WaitDI,
ModbusWrite (COIL/REG), WaitModbus (COIL/REG/IN),
TcpSend, TcpRecv, Label, Jump. Comment: "!"

## Build locally (MSVC)
cl /EHsc /std:c++17 /O2 /MT /DUNICODE /D_UNICODE main.cpp /Fe:ArmUI.exe /link /SUBSYSTEM:WINDOWS comctl32.lib winhttp.lib user32.lib gdi32.lib shell32.lib

## Cloud build
Push to main -> Actions -> Artifacts -> ArmUI.exe

## Firmware NOTE
Requires firmware with program engine (PSRAM). Arduino IDE: Tools -> PSRAM -> OPI PSRAM.