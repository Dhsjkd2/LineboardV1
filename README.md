# Guide
## Build system

Pre-requisites:

Ninja, CMake

To build, simply go to project root and do ```build.bat clean```. This should generate a clean build
If you do not want a clean build, simple omit the "clean" argument: ```build.bat```

Currently, the tool does NOT support automatically flashing. To do so, navigate to the /build folder and grab the .elf file and manually upload it via OpenOCD or drag-n-drop

## Documentation
