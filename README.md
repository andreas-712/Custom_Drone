# Drone Firmware using STM32CubeIDE  

## Key capabilities
The drone supports movements in all axis except for spinning about Z. The PID flight stabilization algorithm adjusts the controller's joystick dead-zone to reach zero-acceleration when the user is hands-off. The aim is to also adjust velocity to achieve hovering during the calibration state without additional pilot adjustments.

## Components

This part of the drone project contains the pin initialization, and contains all the firmware to interact with peripherals.  
Devices include:  
- IMU for flight stabilization
- electronic speed controller (ESC) to handle driving the motor
- controller Pi 4 to stream joystick commands and prospectively enable CV
- STM32 NUCLEO board which handles all flight control logic and interactions with the ESC

## Communication protocols and important peripherals
- DMA for handling transfers high baud rate data such as transferring timer CCR values and receiving IMU data
- I2C for 6-axis IMU data
- SPI for steering commands and drone state transitions
- DShot communication protocol which is constructed by the CPU, loaded into DMA, received by TIM2, outputted to and decoded by the ESC
