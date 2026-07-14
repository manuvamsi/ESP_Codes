# ESP_Codes

ESP32 projects for wireless joystick control and stepper motor testing using ESP-NOW protocol.

## Projects

**axis_value** -- Reads joystick X-axis analog value from pin 34 and prints to serial monitor.

**esp_sender** -- Reads joystick value from pin 4, applies moving average filter, and sends over ESP-NOW to a receiver.

**esp_receiver** -- Receives joystick X value over ESP-NOW and prints to serial.

**esp_RX_distance** -- Receives ESP-NOW data and also captures RSSI from promiscuous mode to estimate wireless range.

**mac_addr** -- Prints the ESP32 MAC address to serial. Used to find the receiver address for ESP-NOW pairing.

**stepper_test** -- Basic stepper motor driver using A4988 on pins 4 (STEP), 5 (DIR), 21 (ENABLE). Runs at 1kHz step rate.

**stepper_CW_ACW** -- Drives stepper one full revolution clockwise, pauses, then one revolution counter-clockwise, repeats.

## Versions

Old development versions of the sender and receiver sketches are in the versions folder.

## Hardware

- ESP32 development board
- Joystick module (X-axis analog output)
- A4988 stepper driver
- Bipolar stepper motor (200 steps/rev, 1.8 deg/step)
- External motor power supply (8-35V)

## Wiring Notes

ESP-NOW projects use WiFi in station mode. Each sender needs the receiver MAC address.

Stepper projects use GPIO4 (STEP), GPIO5 (DIR), GPIO21 (ENABLE). A4988 enable is active low. Pins 6-11 are avoided as they are reserved for onboard SPI flash.
