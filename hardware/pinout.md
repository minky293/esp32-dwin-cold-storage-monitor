# Hardware Pinout & Notes

## Display & Controller
- Controller: ESP32-WROOM-DA
- HMI: DWIN 7.0-inch DMG10600T070_09WTC (T5L / DGUS)
- Interface: UART

## Signal Mapping
| Signal | ESP32 GPIO | Direction | Notes |
| :--- | :--- | :--- | :--- |
| DWIN TX | GPIO 17 | ESP32 -> DWIN | USB serial နဲ့ conflict ဖြစ်မဖြစ် စစ်ပါ |
| DWIN RX | GPIO 16 | DWIN -> ESP32 | Voltage level / pull-up စစ်ပါ |
| DS18B20 Data | TBD | Bidirectional | 4.7k ohm pull-up to 3.3V |
| TTP223 Door | TBD | Input | Active high/low စစ်ပါ |

## Wiring Diagram

![Wiring diagram](../images/wiring_diagram.png)