# ESP32-C3 Smart Home System

An ESP32-C3 smart-home prototype built with ESP-IDF and ESP RainMaker. It combines local sensors and alarms with a cloud-connected control and monitoring interface.

## Features

- PIR motion sensing with filtering and a qualified RainMaker motion alert.
- DHT11 temperature and humidity monitoring.
- OLED status display for sensor readings and OTA progress.
- Local LED and active-low buzzer alarms.
- RainMaker control and telemetry, with environment reports rate-limited to reduce MQTT traffic.
- HTTPS OTA updates with progress reporting and completion handling.
- Physical Wi-Fi reset/re-provisioning button.
- FreeRTOS tasks for sensor monitoring, outputs, display, networking, and Wi-Fi reset handling.

## Hardware and GPIO connections

The pin assignments below are taken from `main/main.c` and target the XIAO ESP32-C3 configuration.

| Module | ESP32-C3 GPIO | Connection notes |
| --- | ---: | --- |
| PIR sensor output | GPIO4 | Connect sensor ground to board ground; use a compatible 3.3 V logic output. |
| External LED | GPIO5 | Use a current-limiting resistor. |
| Active-low buzzer input | GPIO3 | The project drives LOW to sound the buzzer. Check module voltage compatibility. |
| DHT11 data | GPIO10 | Use a 4.7–10 kΩ pull-up to 3.3 V if the module does not include one. |
| OLED SDA | GPIO6 | I2C address configured as `0x3C`. |
| OLED SCL | GPIO7 | Power the display from a compatible supply. |
| Wi-Fi reset pushbutton | GPIO21 | Connect a two-pin momentary button between GPIO21 and GND; the firmware enables an internal pull-up. |
| RainMaker app LED | GPIO20 | Configured as the application-controlled LED output. |

Confirm module pinouts and voltage requirements before wiring. Do not connect a 5 V signal directly to an ESP32-C3 GPIO.

## Requirements

- ESP-IDF 5.5.6
- ESP-IDF Component Manager
- XIAO ESP32-C3 (or a compatible ESP32-C3 board with the GPIO connections above)
- ESP RainMaker mobile app/account for cloud provisioning and controls

The project manifest and `dependencies.lock` declare the managed components. `managed_components/` is generated locally and is intentionally not tracked.

## Build, flash, and monitor

Run these commands from an ESP-IDF-enabled terminal in the project directory:

```shell
idf.py set-target esp32c3
idf.py build
idf.py -p COMx flash monitor
```

Replace `COMx` with the serial port for your board. The project uses a custom partition table in `partitions.csv`; both OTA application slots are 1700 KiB, so check the build output for application-size warnings.

After flashing, follow the ESP RainMaker app's BLE provisioning flow to connect the device to Wi-Fi. Press the external Wi-Fi reset button to clear the saved Wi-Fi configuration and provision again.

## Repository layout

```text
main/                 Firmware source and component manifest
partitions.csv        Custom NVS and dual-OTA partition layout
dependencies.lock     Resolved ESP-IDF component versions
sdkconfig.defaults    Project configuration defaults
CMakeLists.txt        ESP-IDF project definition
```

## Configuration and privacy

The generated `sdkconfig`, local VS Code settings, build output, and downloaded managed components are excluded from Git. Wi-Fi credentials should be entered through provisioning; do not commit credentials, RainMaker device identifiers, private keys, or signed OTA URLs.
