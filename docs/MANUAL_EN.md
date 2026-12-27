# NODO — User Manual

CAN bus relay controller · Erko-Electronics
Open-source firmware (GPL-3.0): https://github.com/erkoelectronics/NODO
Contact: office@erkoelectronics.com

---

## Contents

1. [What NODO is](#1-what-nodo-is)
2. [Safety — read before installing](#2-safety--read-before-installing)
3. [Specifications](#3-specifications)
4. [Wiring](#4-wiring)
5. [Controls: buttons, display, LED](#5-controls-buttons-display-led)
6. [First start](#6-first-start)
7. [Teaching a button](#7-teaching-a-button)
8. [Triggers and conditions](#8-triggers-and-conditions)
9. [Work modes](#9-work-modes)
10. [Anti-theft: start lock and fuel alarm](#10-anti-theft-start-lock-and-fuel-alarm)
11. [Live data and fuel](#11-live-data-and-fuel)
12. [USB-CAN adapter (SLCAN)](#12-usb-can-adapter-slcan)
13. [Serial commands](#13-serial-commands)
14. [Menu map](#14-menu-map)
15. [Troubleshooting](#15-troubleshooting)
16. [Building and flashing the firmware](#16-building-and-flashing-the-firmware)
17. [License](#17-license)

> The device menu is available in Polish and English (Settings > Jezyk / Language). Menu names below are the English ones.

---

## 1. What NODO is

NODO connects to a vehicle’s or machine’s CAN bus with two wires. It receives frames, learns the frame of a chosen button and uses it to switch two relays.

Typical uses:

- **exhaust flap** opened with a steering-wheel button, or only in Sport mode,
- **auxiliary lights** switched with a factory switch,
- **start lock** for a machine (e.g. an excavator), released with a hidden click sequence,
- **fuel level logging** with an alarm when fuel disappears.

Everything is configured on the device itself (OLED display and 3 buttons). A computer is only needed for advanced features (Live data, log export, USB-CAN adapter).

## 2. Safety — read before installing

- Install with the battery disconnected or the ignition off, with a fuse on the power lead.
- **Do not use NODO to control safety-related systems**: brakes, steering, airbags, engine ECU or fuel pump power.
- Wire the start-lock relay **only into the starter request signal**. Locking while driving then cannot stop the engine.
- By default NODO is **listen-only**: it never transmits and does not acknowledge frames. Turning ACK on (Settings > CAN) changes that — do it deliberately.
- Do not add a 120 Ω terminator — NODO taps into an existing bus that is already terminated.
- Exhaust and lighting modifications must comply with the regulations in your country.
- The software comes **with no warranty** (see the GPL-3.0 license). Installation and use are at your own risk.

## 3. Specifications

| Parameter | Value |
|---|---|
| MCU | ESP32-S3 |
| CAN controller | MCP2518FD (40 MHz clock), CAN 2.0A/2.0B — 11- and 29-bit IDs |
| Transceiver | TJA1462 (High-Speed CAN) |
| Bus speeds | 100k, 125k, 250k, 500k, 1M — manual or auto-detect |
| Outputs | 2 relays · [__ A / __ V] |
| Interface | 128×64 OLED, 3 buttons, RGB LED, PL / EN menu |
| Connectivity | USB (console and SLCAN adapter), QWIIC (I2C, 3.3 V) |
| Supply | [__ V] |

> NODO supports **High-Speed CAN**. Low-speed fault-tolerant CAN (e.g. 100k K-CAN in older BMWs), FlexRay and MOST are different standards — NODO cannot read them.

## 4. Wiring

| NODO wire | Connect to |
|---|---|
| CAN-H | bus CAN-H |
| CAN-L | bus CAN-L |
| +12 V | fused supply (permanent or switched — see below) |
| GND | vehicle ground |
| Relay RL1 / RL2 | the load (flap valve, lights, starter line…) |

**Permanent or switched supply?**

- *Switched (ignition)* — NODO runs only with the ignition on. Fine for exhaust flaps and lights.
- *Permanent* — NODO runs all the time (the screen can sleep). Anti-theft mode works with both, because the fuel level is kept in non-volatile memory.

**QWIIC connector.** A standard 4-pin JST-SH socket (SparkFun Qwiic / Adafruit STEMMA QT compatible) for external I2C modules. It is a separate I2C bus (SCL = IO2, SDA = IO3, 3.3 V, 100 kHz), independent of the display. Connect only 3.3 V modules. The `i2c` serial command lists the addresses of the connected modules.

**Where to tap?** Into the bus that carries the button’s frame, as close as possible to where the load is installed. Field-tested example: **BMW F06** — K-CAN2 (500 kbit/s) at the TCB module in the trunk, twisted pair yellow/red (CAN-H) and yellow/brown (CAN-L).

## 5. Controls: buttons, display, LED

| Button | Action |
|---|---|
| Right | cursor up |
| Left | cursor down |
| OK | select / change value |
| Left + Right together | back / cancel |
| OK held 3 s | learn the selected byte (in the frame monitor) |

After power-on the logo shows for 2 s, then the main menu. The screensaver (Settings > Display) turns off the screen and LED after one minute — CAN and relays keep working. The first press only wakes the screen.

**RGB LED**

| Colour | Meaning |
|---|---|
| green | Active mode |
| blue | Listen mode |
| short red blink every 2 s | Anti-theft — locked |
| cyan | Anti-theft — unlocked |
| fast red blinking | fuel alarm (waiting for confirmation) |
| blinking yellow | CAN bus error |
| white | while teaching: “press and hold” |

## 6. First start

1. Connect NODO and switch the ignition on.
2. Go to **Settings > CAN > Auto-detect**. NODO tries each speed (listen-only) and picks the one with the most valid frames. The result is saved.
3. In **Logs > Teach**, check that the RX counter and the number of IDs grow. State “OK” means the bus is running.
4. Change the language in **Settings > Jezyk / Language**.

## 7. Teaching a button

### Method 1 — guided (recommended)

**Outputs > Find button**

1. **Idle learning (10 s)** — touch nothing. NODO learns the normal bus traffic (counters, clocks) so it won’t mistake it for the button.
2. **3 rounds** — the screen alternates **PRESS and hold** (LED white) and **RELEASE**. Timings are random; follow the prompts as they appear.
3. After three rounds NODO shows the frame it found with a live preview: *Now: PRESSED / released*. Check it reacts to your button, then choose **Save -> RL1**, **RL2** or **Code** (anti-theft code).

If you get “Not found”, repeat and keep the button held for the whole PRESS prompt.

### Method 2 — manual (advanced)

**Logs > Teach** → OK = ID list → select an ID → byte monitor (hex value and bits). Put the cursor on the byte that changes, **hold OK for 3 s**, release, then trigger the event in the vehicle. The first change of that byte is captured — assign it to RL1, RL2 or the code.

## 8. Triggers and conditions

**Outputs > Trigger RL1 / RL2** (available once a frame is learned)

| Option | Values |
|---|---|
| Mode | **EDGE +** (button pressed), **EDGE −** (released), **STATE** (relay on for as long as the state lasts), **2x CLICK** (two presses within 3 s), **OFF** |
| Action | ON, OFF, TOGGLE, PULSE (not used in STATE mode) |
| Pulse | 100, 250, 500, 1000, 2000, 5000 ms |
| Condition | an extra condition, e.g. “only in Sport mode” |
| Delete | clears the trigger |

Teach a **condition** from the trigger menu: *Condition > Learn condition*. It works like button teaching, but the screen asks you to **TURN ON / TURN OFF** the state (e.g. Sport mode) and the windows are longer.

- **Condition: ON / OFF** — disable the condition without deleting it.
- **Invert: YES** — the trigger works only when the condition is *not* met.
- If the condition frame disappears for 3 s, the condition counts as not met (fail-safe).

Example: exhaust flap — STATE mode on the drive-mode frame (open only in Sport), or EDGE + / TOGGLE on a steering-wheel button with a “Sport” condition.

## 9. Work modes

**Work mode** in the main menu:

| Mode | Behaviour |
|---|---|
| Active | triggers switch the relays |
| Listen | monitoring and teaching only; relays only by hand (Outputs) |
| Anti-theft | start lock + fuel alarm; the other relay works as in Active |

To turn CAN off completely: **Settings > CAN > CAN: OFF**.

## 10. Anti-theft: start lock and fuel alarm

### Setup (**Anti-theft** menu)

1. **Code: learn** — teach the button used to unlock (e.g. a rarely used switch in the cab).
2. **Clicks** — how many presses unlock (1–5, default 2). The exact count matters: a 1.5 s pause ends the entry; too many or too few = stays locked.
3. **Relay** — RL1 or RL2 as the lock relay.
4. **Contact**:
   - **NO** (recommended) — relay on = start allowed. No coil current while parked, and disconnecting NODO also prevents starting.
   - **NC** — relay on = locked.
5. **Fuel alarm** — drop threshold (OFF, 5, 10, 15, 20, 30, 50) in the fuel source’s units (chapter 11).
6. **Enable mode**.

The mode cannot be enabled without a learned code.

### How it works

- After power-on NODO is **always locked**.
- Correct code → **unlocked** (cyan LED, “[UNLOCKED]” in the menu).
- **30 s of CAN silence** (ignition off, bus asleep) → **locked** again.
- From the menu: *Unlock* / *Lock now* (e.g. for service).
- The lock relay cannot be switched by hand in the Outputs menu (shown as “LOCK”).

### Fuel alarm

- **After parking**: NODO keeps the last fuel level (also across power loss). When the ignition comes on it waits 10 s for the reading to settle, then compares. Drop ≥ threshold → “while parked” alarm.
- **While running**: drop ≥ threshold within 10 minutes → alarm.
- On alarm the screen wakes with a message (*OK = confirm*), the LED blinks red fast and the event is written to `alarms.csv` (export — chapter 11).

> With the ignition off the bus is usually silent — a theft isn’t seen while it happens, but it is detected the next time the ignition comes on.

## 11. Live data and fuel

### Live data

Up to 6 values computed from CAN frames, shown in **Logs > Live data**. Define them over the serial port:

```
sig <1-6> <name> <id hex> <byte> <1|2> <le|be|les|bes> <scale> <offset> <unit> [decimals]
```

- `le` / `be` — byte order for 2-byte values (Intel / Motorola), `les` / `bes` — signed.
- value = raw × scale + offset.

Examples:

```
sig 1 RPM 0F3 4 2 le 0.25 0 rpm 0
sig 2 FUEL 3E0 1 1 le 0.5 0 % 1
sig 2 del
```

Name: up to 7 characters, unit: up to 5. IDs above 0x7FF are treated as 29-bit.

### Fuel

**Logs > Fuel**

- **Source** — which Live data value is the fuel level (e.g. `L2 FUEL`). Its unit is also the unit of the alarm threshold.
- **Live bar** — current level (bar shown for % units).
- **Sessions** — every power-on starts a new session (up to 50, oldest overwritten). Logged every 60 s, fresh data only.
- **Export Serial** — all logs as CSV over USB.
- **Delete logs**.

Export format (lines starting with `#` are markers; save the rest as .csv):

```
#BEGIN fuel_export.csv
session,time_ms,fuel_percent
12,60000,48.6
#END fuel_export.csv rows=1
#BEGIN alarms.csv
session,time_ms,type,before,after
12,605000,stop,71.0,33.0
#END alarms.csv rows=1
```

`time_ms` is time since power-on (NODO has no real-time clock). `type`: `stop` = lost while parked, `live` = lost while running.

## 12. USB-CAN adapter (SLCAN)

NODO works as a USB-CAN adapter using the **SLCAN (Lawicel)** protocol, e.g. with **SavvyCAN**:

1. Connect NODO over USB.
2. SavvyCAN → *Connection > Add new device* → **LAWICEL/SLCAN Serial**, choose NODO’s port.
3. Set the speed in the program or keep the device’s speed.

- Opening with `L` = always listen-only.
- Transmitting works only when opened with `O` **and** ACK is enabled (Settings > CAN).
- While the port is used as an adapter, debug messages are suppressed.

## 13. Serial commands

Serial terminal (USB), end each command with Enter:

| Command | Action |
|---|---|
| `help` | command list |
| `can` | bus status (speed, ACK, counters, errors) |
| `ver` | firmware version |
| `i2c` | scan the QWIIC bus and list device addresses |
| `export` | fuel and alarm logs as CSV |
| `sigs` | list Live data values |
| `sig …` | define a value (chapter 11) |

## 14. Menu map

```
MENU
├── Work mode ............. Active / Listen / Anti-theft
├── Anti-theft ............ Enable mode | Unlock | Lock now
│                           Code · Clicks · Relay · Contact · Fuel alarm
├── Logs
│   ├── Teach ............. CAN status → ID list → byte monitor (OK 3 s = learn)
│   ├── Live data
│   └── Fuel .............. Live bar · Sessions · Export · Delete logs · Source
├── Outputs ............... RL1 / RL2 manual · Trigger RL1 / RL2 · Find button
└── Settings .............. Bluetooth* · Display · CAN · Info · Reset · Jezyk / Language
```

\* Bluetooth: only a stored setting for now — the feature is not implemented yet.

## 15. Troubleshooting

| Symptom | What to check |
|---|---|
| RX = 0, “No CAN traffic” | Ignition on? CAN-H/CAN-L swapped? Is it High-Speed CAN (not 100k K-CAN, FlexRay, MOST)? Run auto-detect. |
| State “BUS ERROR”, LED blinking yellow | wrong speed or shorted line; run auto-detect |
| “OK (OVF)” | frames lost under very heavy traffic; usually harmless |
| Teaching: “Not found” | hold the button for the whole PRESS window and release on RELEASE; the button may be on another bus |
| Button does nothing in Active mode | trigger Mode not OFF? Condition met (“Now: MET”)? |
| Anti-theft won’t enable | learn the code first |
| Machine won’t start | Anti-theft is locked — enter the code or unlock from the menu |

## 16. Building and flashing the firmware

Requires [PlatformIO](https://platformio.org/) (VS Code or CLI).

```
git clone https://github.com/erkoelectronics/NODO.git
cd NODO
pio run                 # build
pio run -t upload       # flash over USB
pio device monitor      # console, 115200
```

Libraries (fetched automatically): Longan_CANFD, Adafruit SSD1306, Adafruit GFX, Adafruit BusIO.

Build options (in `src/main.cpp` or `build_flags`):

| Constant | Meaning |
|---|---|
| `CAN_RATE_DEFAULT` | default speed (index: 0=100k … 3=500k, 4=1M) |
| `CAN_ACK_DEFAULT` | 0 = listen-only (default), 1 = with ACK |
| `FUEL_CAN_ID`, `FUEL_BYTE`, `FUEL_SCALE` | default fuel source without Live data |
| `CAN_SERIAL_DUMP` | 1 = print every frame (diagnostics) |

User settings live in NVS and survive firmware updates.

## 17. License

The NODO firmware is open source under the **GNU GPL v3.0 or later** — you may use, modify and distribute it, provided that modified source code is shared under the same license. Full text: [LICENSE](../LICENSE).

The hardware design (schematic, PCB) is not part of this repository. Ready-made devices: **office@erkoelectronics.com**.

© 2026 Eryk Kozina, Erko-Electronics, Tarnowskie Góry, Poland
