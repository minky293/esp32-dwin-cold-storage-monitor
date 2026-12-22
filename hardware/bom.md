# Bill of Materials (BOM) — Cold Storage Monitor

| Item | Component / Part | Qty | Voltage / Specs | Notes / Role |
| :--- | :--- | :---: | :--- | :--- |
| 1 | ESP32-WROOM-DA | 1 | 3.3V logic, Wi-Fi | Main controller, UART, MQTT telemetry |
| 2 | DWIN HMI Display | 1 | DMG10600T070_09WTC (7.0", T5L/DGUS) | Local UI, setpoint & alarm display |
| 3 | Temperature Sensor | 1 | DS18B20 (1-Wire) | Cold room temperature sensing |
| 4 | Pull-up Resistor | 1 | 4.7k ohm (1/4W) | 1-Wire data line pull-up to 3.3V |
| 5 | Door Sensor | 1 | TTP223 Capacitive Touch / Switch | Door open/close detection |
| 6 | Power Supply (PSU) | TBD | Match DWIN & ESP32 rail | Verify current headroom & common GND |
| 7 | UART / Sensor Harness | TBD | Twisted/shielded cable | Keep UART & 1-Wire runs clean |

## Verification Notes
- Confirm `GPIO 17` (UART TX) does not conflict with USB serial during flashing/debugging.
- Confirm `GPIO 16` (UART RX) signal levels and ground reference before powering the HMI.
- Update `Qty` and `Voltage / Specs` once final enclosure wiring is locked.