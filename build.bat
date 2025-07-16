@echo off
REM Clean build folder
rmdir /s /q build

REM Create new build folder
mkdir build

REM Run Ninja
cmake -G Ninja -S . -B build -DPICO_SDK_PATH=C:/Users/PARBU/pico-sdk

REM Build the project 
cmake --build build
