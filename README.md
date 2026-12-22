# esp32-dwin-cold-storage-monitor
this is the Demo for industrial Cold storage Ui Display 

# ESP32 DWIN Cold Storage Monitoring System

## Overview

An IoT-based cold storage monitoring system
using ESP32, DWIN HMI and DS18B20 temperature sensor.

## Hardware Components

- ESP32-WROOM-DA
- DWIN 7.0-inch DMG10600T070_09WTC
- DS18B20 Temperature Sensor
- TTP223 Capacitive Touch Sensor
- Wi-Fi Connectivity

## Features

- Real-time temperature monitoring
- Configurable temperature setpoint
- High and low temperature alarms
- Alarm acknowledgement (ACK)
- Door status monitoring
- DWIN UART communication
- MQTT telemetry and remote monitoring
- Wi-Fi configuration
- Non-blocking firmware architecture

## System Architecture

ESP32 acts as the main controller.

DS18B20 provides temperature measurements.
TTP223 provides door status.
DWIN displays system information.
MQTT provides remote communication.

## Repository Structure

- firmware/   - ESP32 source code
- dwin-hmi/   - DWIN DGUS interface files
- hardware/   - Circuit and hardware design
- docs/       - Technical documentation
- images/     - Project images

## Development Status

Under Development.

## License

MIT License
