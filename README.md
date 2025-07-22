# Guide
## Build system

Pre-requisites:

Ninja, CMake

To build, simply go to project root and do ```build.bat clean```. This should generate a clean build
If you do not want a clean build, simple omit the "clean" argument: ```build.bat```

Currently, the tool does NOT support automatically flashing. To do so, navigate to the /build folder and grab the .elf file and manually upload it via OpenOCD or drag-n-drop

## Documentation

Libraries needed: FreeRTOS-Kernel, Pico SDK

Please install them in ```C:/User/{USER}``` and then use the commands: <br>
```set PICO_SDK_PATH=PATH/TO/SDK``` or <br>
```set FREERTOS_KERNEL_PATH=PATH/TO/FREERTOS```<br>
 to properly build. Please note, you also need the file "FreeRTOS_Kernel_import.cmake"

## Errors

1. Make sure to check for semicolons in header files. Will cause very obscure errors
2. Make sure to use ```extern``` for defining global variables 

## Docs

Make sure that when ```RX_SEM_LOCK``` is called, a corresponding ```RX_SEM_UNLOCK``` is also called otherwise it will cause a syntax error.

Make sure the main "task" is wrapped into a FreeRTOS task

Make sure ```int main()``` calls vTaskScheduler to start FreeRTOS

## Errata

Pins 14 and 15 are for I2C port 1 and the SDA and SCL have been inverted. The ESP32 has been adjusted for this, but it renders the EEPROM unuseable
