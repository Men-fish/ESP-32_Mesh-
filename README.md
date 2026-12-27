# ESP32-C6 Mesh 1.4.1

Firmware for physical ESP32-C6 nodes with a ST7789 240×240 LCD, three buttons and three LEDs. Peer-to-peer messaging over IEEE 802.15.4, controlled flooding and delivery/read receipts. This repository contains the physical-device firmware only.

## Build

Use Arduino CLI with the Espressif ESP32 board package version 3.3.5. Select ESP32C6 Dev Module, 4 MB flash, default partition scheme (the `spiffs` partition is used for sent-message records), and default USB CDC on boot settings.

```sh
arduino-cli core install esp32:esp32@3.3.5
arduino-cli compile --fqbn esp32:esp32:esp32c6:FlashSize=4M,CDCOnBoot=default mesh_final_native
```

The Arduino sketch starts the native C application. Pin assignments are in `mesh_final_native/src/board_config.h`. The font license is included in `mesh_final_native/src/FONT_LICENSE.txt`.
