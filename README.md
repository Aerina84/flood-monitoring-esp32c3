# Flood Monitoring System (ESP32-C3)
EGB 4143 Real-Time Embedded Systems, Sep 2026

Water level monitoring with local LEDs/buzzer and cloud features
via ESP RainMaker Classic: app control, push notifications,
Alexa voice, OTA updates, Espressif Insights.

## Hardware
Seeed XIAO ESP32-C3, water level sensor, 3 LEDs, buzzer, push button.

| Part | GPIO |
|---|---|
| Sensor signal / power | 3 / 4 |
| LED green / yellow / red | 5 / 6 / 7 |
| Buzzer | 10 |
| Reset button (BOOT) | 9 |

## Risk levels
Normal / Watch (25%) / Warning (50%) / Critical (75%), hysteresis 5%.

## Firmware
ESP-IDF, FreeRTOS: sensor, process, cloud and notification tasks
connected by queues, an event group and timers (water_monitor.c).

## Build and flash
idf.py set-target esp32c3
idf.py build
idf.py -p COMx flash monitor

## Link(s)
Video: https://youtu.be/qWKCCLmB4kg
