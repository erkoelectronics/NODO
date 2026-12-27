# NODO — CAN bus relay controller

Open-source firmware for **NODO** by Erko-Electronics: a small device that listens to a vehicle’s or machine’s CAN bus, learns the frame of a button you already have and switches two relays.

- Exhaust flap on a steering-wheel button — or only in Sport mode
- Auxiliary lights on a factory switch
- Anti-theft: hidden start lock (N clicks of a learned button) + fuel-drop alarm
- Fuel level logging with CSV export
- Live data, USB-CAN adapter (SLCAN / SavvyCAN), PL / EN menu
- Listen-only by default — invisible to the vehicle

📖 **Manual:** [English](docs/MANUAL_EN.md) · [Polski](docs/INSTRUKCJA_PL.md)

## Hardware

ESP32-S3 · MCP2518FD (40 MHz) · TJA1462 High-Speed CAN transceiver · SSD1306 128×64 OLED · 3 buttons · RGB LED · 2 relays · QWIIC connector (I2C: SCL = IO2, SDA = IO3).

Only the firmware is open source. The hardware design is not published — ready-made devices: **office@erkoelectronics.com**. Pin assignments are listed at the top of [`src/main.cpp`](src/main.cpp).

## Build

```
git clone https://github.com/erkoelectronics/NODO.git
cd NODO
pio run -t upload
```

Requires [PlatformIO](https://platformio.org/). Libraries are fetched automatically.

## Safety

Do not use NODO to control safety-related systems (brakes, steering, airbags, engine or fuel-pump power). Wire the anti-theft relay only into the starter request line. See the manual for details.

## License

Firmware: [GNU GPL v3.0 or later](LICENSE). Contributions welcome — open an issue or a pull request.

© 2026 Eryk Kozina, Erko-Electronics · office@erkoelectronics.com
