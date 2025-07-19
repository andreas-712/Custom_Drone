# Drone Firmware using STM32CubeIDE

## Programmed in C with FreeRTOS

This part of the drone project contains the pin initialization, and contains all the firmware to interact with peripherals. 
Peripherals include IMU (inertial and magnetic) data, PWM to motors, downtime timers, and a GPS tracker.
The correspoding NUCLEO board is the slave in the SPI protocol with a Pi 4.
