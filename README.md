# PCAT Smart Farm Kit

Firmware for the ESP32-S3 boards in the PCAT Smart Farm Kit. A Master board and one or more Slave boards talk to each other over LoRa 2.4 GHz (E28-2G4M20SX / SX1280). The Master forwards data to the server over WiFi and MQTT. Data is shown on the website https://iot.pcat.in.th/Smart_PCAT.

Current firmware: **1.15.0**

## Folders

| Folder | Board | Description |
|---|---|---|
| `smart_pcat_master/` | Master (LoRa ID 0) | Connects to WiFi + MQTT, collects data from every Slave over LoRa and sends it to the server, and forwards valve / mode commands to the Slaves |
| `smart_pcat_slave/` | Slave (LoRa ID 1–16) | Installed in the field plot. Reads the soil sensors (RS485), reads air temperature / humidity, opens and closes the valve, and has a power-save mode (WiFi off, LoRa only) |

Both files use the same code. The only difference is `#define LORA_MASTER` (1 = Master, 0 = Slave).

## Hardware

- ESP32-S3
- LoRa 2.4 GHz E28-2G4M20SX (SX1280)
- RS485 (Modbus RTU), TX=48 RX=45
  - 7-in-1 soil sensor (UID 1): moisture, temperature, EC, pH, N, P, K
  - Temperature / humidity sensor (UID 2)
- AM2302 (DHT22): Master on IO47, Slave on IO39
- Motorized water valve: IO47 / IO21 (Slave), RELAY1 = IO1, RELAY2 = IO2
- LED IO13, SW1 button IO6, IN1 IO11, IN2 IO38
- TPL5010 watchdog (DONE = IO12)

## Required libraries (Arduino IDE)

- ESP32 board package (Espressif), Board: **ESP32S3 Dev Module**
- RadioLib
- PubSubClient
- DHT sensor library (Adafruit)

## Flashing

1. Open `smart_pcat_master/smart_pcat_master.ino` or `smart_pcat_slave/smart_pcat_slave.ino` in Arduino IDE.
2. Select the ESP32S3 Dev Module board and the port, then press Upload.
3. Later updates can be done over OTA: open `http://<device IP>/`, choose the `.bin` file (Sketch → Export Compiled Binary), and press update.

## First-time setup

1. Hold SW1 while powering on (about 1 second). The device enters config mode.
2. Connect to the WiFi network `Smart-PCAT-<device ID>` (no password) and open http://192.168.4.1
3. Enter the WiFi details, MQTT server (topic `PCAT_Kit`), and LoRa ID, then save.

WiFi and MQTT passwords are stored only in the device's memory (NVS). They are not in the source code.
