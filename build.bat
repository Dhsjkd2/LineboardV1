@echo off
REM Clean build folder
if /I "%1" == "clean" (
    rmdir /s /q build
)
::if /I "%2" == "flash" ()

REM Create new build folder
mkdir build

REM Run Ninja
cmake -G Ninja -S . -B build -DPICO_SDK_PATH=C:\Users\danqi\pico-sdk

REM Build the project 
cmake --build build
