# NarcoBand — Wearable Narcolepsy Monitoring and Alert System
**Project ID:** S262604  
**Institution:** Qatar University  
**Firmware Version:** 1.4.0

## Project Overview
NarcoBand is a wearable monitoring and alerting prototype designed to support individuals with narcolepsy through continuous physiological monitoring, movement analysis, vibration alerts, and Bluetooth Low Energy communication with a custom iOS application.

## Hardware Components
- Seeed Studio XIAO ESP32-C3
- MAX30102
- DS18B20
- Grove GSR Sensor
- MPU-6050
- Vibration Motor
- Rechargeable Battery

## Software Requirements
- Arduino IDE
- ESP32 Board Package
- NimBLE-Arduino 2.x
- OneWire
- DallasTemperature

## Installation
1. Download or clone this repository.
2. Open NarcolepsyBracelet.ino in Arduino IDE.
3. Install the required libraries.
4. Select the Seeed XIAO ESP32-C3 board.
5. Connect the microcontroller via USB.
6. Compile and upload the firmware.
7. Open the Serial Monitor at 115200 baud.

## Mobile Application
The NarcoBand iOS application is distributed through Apple TestFlight and requires iOS 17.0 or later. Users must obtain developer authorization for their Apple ID before installing the application.

## Disclaimer
NarcoBand is an academic engineering prototype intended for monitoring and alerting purposes. It is not a clinically validated medical device.
