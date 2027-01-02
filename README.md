# FLUXOINO

![logo](img/logo_animated.gif)

## :potable_water: Arduino water flow watchdog

*(protection against water leaks)*

I made this project after having some leakages and being caught by a very expensive water bill! :receipt: :money_with_wings:
The goal is not only an Arduino water flow sensor, but a small "robot" that closes the water by itself when it detects a leakage (the "leakage watchdog").

- Hall water flow sensor + solenoid valve + 16x2 LCD + Home Assistant (MQTT)
- made for the Arduino Nano R3 (ATmega328P) and the ENC28J60 Ethernet module

**Contents:** [Features](#features) · [Quick start](#quick-start) · [Materials](#materials) · [Wiring](#wiring) · [Build and upload](#build-and-upload) · [Configuration](#configuration) · [Leakage watchdog](#leakage-watchdog) · [LCD](#lcd) · [Home Assistant](#home-assistant) · [Usage examples](#usage-examples) · [Troubleshooting](#troubleshooting) · [How it works](#how-it-works) · [Tests](#tests) · [Upgrading from 1.0.0](#upgrading-from-100)

## Features

| Feature | Description | Needs |
|---------|-------------|-------|
| Flow meter | water flow in L/min and m³/h, updated every second | flow sensor |
| Leakage watchdog | closes the valve by itself when the average flow stays too high | valve |
| Remote valve | opens and closes the water from Home Assistant | valve, network |
| Leakage level | 0 to 100 %: how close the watchdog is to closing the valve | flow sensor |
| Home Assistant | entities appear by themselves (MQTT discovery), with online/offline status | network |
| LCD | flow, leakage level, valve and connection state | LCD |
| Power cut memory | a closed valve stays closed after a power cut | valve, network |
| Standalone mode | works without network: flow meter, LCD and watchdog | - |
| Debug mode | prints every sample on the serial monitor | USB |
| Wiring test | a separate sketch that checks each component on its own | USB |

LCD, valve and network are optional: see [Configuration](#configuration).

## Quick start

1. Wire the components ([Wiring](#wiring)).
2. Install the libraries and the CH340 driver ([Build and upload](#build-and-upload)).
3. Upload [fluxoino_wiring_test](fluxoino_wiring_test/fluxoino_wiring_test.ino), open the serial monitor at 9600 baud and test each component.
4. Set your addresses in [fluxoino/config.h](fluxoino/config.h): at least `MQTT_BROKER_ADDRESS` and `DEVICE_IP_ADDRESS`. If your broker has a password, [create `secrets.h`](#broker-with-user-and-password).
5. Upload [fluxoino](fluxoino/fluxoino.ino). The device **Fluxoino** shows up in Home Assistant.

No network? Set `USE_HOME_ASSISTANT` to `false` and skip the network steps ([example](#standalone-watchdog-no-network)).

## Materials

- Arduino Nano R3 (ATmega328P)
- water flow sensor G 1/2" (450 pulses per liter, up to 30 L/min)
- power supply 12 V DC (2 A)
- 1 x 10 kΩ resistor (flow sensor pull-up)

Only with the valve:

- solenoid valve 3/4" 12 V, **normally open** (it closes when energised)
- 1 x N-channel MOSFET 60 V 30 A (FQP30N06L)
- 1 x rectifier diode 1 A 50 V
- 1 x 10 kΩ resistor (gate pull-down)

Only with Home Assistant:

- ENC28J60 Ethernet module
- 1 x 3.3 V voltage regulator (LD1117V33)
- 1 x electrolytic capacitor 10 µF / 25 V
- 1 x ceramic capacitor 100 nF

Only with the LCD:

- 16x2 LCD (HD44780)
- 1 x 10 kΩ linear potentiometer (contrast)

## Wiring

![wiring](img/fluxoino_wiring.png)

Interactive version, step by step: [circuito.io](https://www.circuito.io/static/reply/index.html?solutionId=65010bbd91d445002e8974a5&solutionPath=storage.circuito.io)

Some wires overlap in the picture, and the diode is hard to follow. When in doubt, follow the tables below.

### Power and valve

| From | To |
|------|----|
| power supply 12 V (+) | Arduino Nano VIN (pin 30) |
| power supply 12 V (+) | valve coil, terminal 1 |
| power supply 12 V (+) | diode **cathode** (the side with the stripe) |
| power supply (-) | Arduino Nano GND (pin 29) |
| valve coil, terminal 2 | MOSFET drain (center) |
| diode anode | MOSFET drain (center) |
| MOSFET source (right) | GND |
| MOSFET gate (left) | Arduino Nano D4 (pin 7) |
| MOSFET gate (left) | GND, through a 10 kΩ resistor |

> [!WARNING]
> The stripe of the diode must point to +12 V. The other way round it is a short circuit as soon as the MOSFET turns on.

### Flow sensor

| Flow sensor | To |
|-------------|----|
| VCC (red) | 5 V (pin 27) |
| GND (black) | GND (pin 29) |
| signal (yellow) | Arduino Nano D2 (pin 5) |
| signal (yellow) | 5 V, through a 10 kΩ resistor |

### LCD

| LCD | To |
|-----|----|
| 1 (VSS), 5 (RW), 16 (K) | GND |
| 2 (VDD), 15 (A) | 5 V |
| 3 (VO) | middle pin of the potentiometer (the other two go to 5 V and GND) |
| 4 (RS) | A0 (pin 19) |
| 6 (E) | D9 (pin 12) |
| 11 (D4) | D5 (pin 8) |
| 12 (D5) | D6 (pin 9) |
| 13 (D6) | D7 (pin 10) |
| 14 (D7) | D8 (pin 11) |

### ENC28J60 and 3.3 V regulator

| From | To |
|------|----|
| LD1117V33 input (right) | 5 V (pin 27) |
| LD1117V33 GND (left) | GND |
| LD1117V33 output (center) | ENC28J60 VCC |
| 10 µF capacitor | (+) to the regulator output, (-) to GND |
| 100 nF capacitor | between regulator input and GND |
| ENC28J60 GND | GND |
| ENC28J60 SO | D12 (pin 15) |
| ENC28J60 SI | D11 (pin 14) |
| ENC28J60 SCK | D13 (pin 16) |
| ENC28J60 CS | D10 (pin 13) |
| ENC28J60 INT | D3 (pin 6), wired in the picture but not used by the sketch |

The module draws much more current than the 3.3 V pin of the Nano can supply, so do use the regulator.
The current still goes through the 5 V regulator of the Nano, which gets hot when fed with 12 V: check it on the first run.

## Build and upload

### Requirements

| Library (Library Manager) | Version | Needed for |
|---------------------------|---------|------------|
| home-assistant-integration (Dawid Chyrzynski) | 2.1.0 | Home Assistant |
| EthernetENC (Juraj Andrassy) | 2.0.5 | ENC28J60 |
| LiquidCrystal | 1.0.7 | LCD |
| Ethernet | 2.0.2 | only for a W5100/W5200/W5500 module |

These are the versions the sizes below were measured with, using the board package *Arduino AVR Boards* 1.8.8.

Arduino Nano clones with the CH340 USB chip need a driver on Windows: [driver](https://bit.ly/44WdzVF), [instructions (pt-BR)](https://bit.ly/3ZqIqc0).

### ENC28J60 library setting

EthernetENC reserves memory for UDP and for 4 TCP connections. Fluxoino needs neither, and the Nano does not have that much memory. **Change these two values**, or the build stops with an error that points here:

| Setting | Library default | Needed | Why |
|---------|-----------------|--------|-----|
| `UIP_CONF_UDP` | 1 | 0 | saves about 7 kB of flash; the sketch does not fit otherwise |
| `UIP_CONF_MAX_CONNECTIONS` | 4 | 1 | saves 210 bytes of RAM; otherwise the board restarts forever |

**Arduino IDE:** open `libraries/EthernetENC/src/utility/uipethernet-conf.h` in your sketchbook folder and change the two `#define` lines. Repeat it whenever you update the library.

**arduino-cli:** nothing to edit, give the values on the command line (next section).

Without UDP there is no DHCP, which is why fluxoino has a fixed address (`DEVICE_IP_ADDRESS`).

### Arduino IDE

- **Board:** *Arduino Nano*
- **Processor:** *ATmega328P (Old Bootloader)*; if the upload fails, try *ATmega328P*

Open `fluxoino/fluxoino.ino`, edit the `config.h` tab and upload.

### arduino-cli

```sh
arduino-cli core install arduino:avr
arduino-cli lib install home-assistant-integration@2.1.0 EthernetENC@2.0.5 LiquidCrystal@1.0.7

arduino-cli compile -b arduino:avr:nano:cpu=atmega328old \
  --build-property "build.extra_flags=-DUIP_CONF_UDP=0 -DUIP_CONF_MAX_CONNECTIONS=1" fluxoino

arduino-cli upload -b arduino:avr:nano:cpu=atmega328old -p COM3 fluxoino
```

### Size of each build

Limits of the Nano: 30720 bytes of flash and 2048 bytes of RAM.

| Build | Flash | Static RAM |
|-------|-------|------------|
| everything enabled (default) | 30184 (98 %) | 1212 |
| without valve | 29318 (95 %) | 1164 |
| without LCD | 28516 (92 %) | 1175 |
| everything enabled, W5x00 module | 29590 (96 %) | 827 |
| standalone (no Home Assistant) | 3864 (12 %) | 81 |
| debug mode | 5396 (17 %) | 260 |

The default build is close to both limits: at its deepest point, fewer than 100 bytes of RAM remain unused (measured in an emulator). A newer library or an added feature may no longer fit.

## Configuration

Everything is in [fluxoino/config.h](fluxoino/config.h).

### Features

| Setting | Default | Description |
|---------|---------|-------------|
| `USE_LCD_DISPLAY` | `true` | 16x2 LCD |
| `USE_HOME_ASSISTANT` | `true` | Home Assistant integration; needs the Ethernet module |
| `USE_WATER_FLOW_VALVE` | `true` | solenoid valve |
| `CAN_CLOSE_WATER_FLOW` | `true` | leakage watchdog: lets fluxoino close the valve by itself |
| `DEBUG_MODE` | `false` | prints every sample on the serial monitor (9600 baud) and **disables Home Assistant** |

### Network

| Setting | Default | Description |
|---------|---------|-------------|
| `NETWORK_MODULE` | `NETWORK_ENC28J60` | `NETWORK_ENC28J60`, or `NETWORK_W5X00` for W5100/W5200/W5500 |
| `DEVICE_IP_ADDRESS` | 192.168.68.200 | fixed address of fluxoino: free, and outside the DHCP range of your router |
| `MQTT_BROKER_ADDRESS` | 192.168.68.93 | address of the MQTT broker, in the same network (mask 255.255.255.0) |
| `DEVICE_MAC_ADDRESS` | 00:20:FA:6E:34:4A | also identifies the device in Home Assistant: use a different one for each fluxoino |

### Flow sensor and watchdog

| Setting | Default | Description |
|---------|---------|-------------|
| `PULSES_PER_LITER` | 450 | from the sensor datasheet |
| `MAX_FLOW_L_PER_MIN` | 30 | highest flow the sensor can measure, from the datasheet |
| `LEAKAGE_THRESHOLD` | 0.3 | average flow taken as a leakage, as a fraction of `MAX_FLOW_L_PER_MIN` (0 to 1) |
| `LEAKAGE_INTEGRATION_WINDOW_SECONDS` | 600 | time constant of the average (10 min) |
| `LAMBDA_EWMA` | 0.98 | weight of the newest flow sample (0.01 to 1); lower = smoother and slower |

The LCD messages (Portuguese) and the pins are in the same file.

## Leakage watchdog

Fluxoino keeps a moving average of the flow. When the average reaches

```
trip level = LEAKAGE_THRESHOLD x MAX_FLOW_L_PER_MIN = 0.3 x 30 = 9 L/min
```

it closes the valve. The average starts again from zero when every tap is closed, when the valve is reopened and when the `flow_reset` button is pressed.

With a constant flow `Q` the valve closes after `-window x ln(1 - trip level / Q)` seconds:

| Constant flow | Default (0.3 = 9 L/min) | `LEAKAGE_THRESHOLD` 0.1 (3 L/min) |
|---------------|-------------------------|-----------------------------------|
| 4 L/min | never | 14 min |
| 6 L/min | never | 7 min |
| 10 L/min | 23 min | 3.6 min |
| 12 L/min | 14 min | 2.9 min |
| 15 L/min | 9 min | 2.2 min |
| 20 L/min | 6 min | 1.6 min |
| 30 L/min | 3.6 min | 1.1 min |

Choose the threshold by looking at your longest normal use (shower, garden, filling a tank). If it closes the water too often, raise the threshold or the window.

**What it does not detect:** any flow below the trip level, however long it lasts. A dripping tap or a running toilet will not close the valve. Use a [Home Assistant automation](#slow-leakage-alert) for those; the sensor itself measures nothing below roughly 1 L/min.

### Reopening the valve

- **With Home Assistant:** turn off `flow_switch`. The closed state survives a power cut.
- **Standalone:** press the reset button of the Nano, or switch it off and on. This also means that a power cut reopens the valve; if the leakage is still there, the watchdog closes it again after the times above.

## LCD

While the valve is open, 3 pages take turns, 10 seconds each:

```
+----------------+  +----------------+  +----------------+
|Fluxo:12.3 L/min|  |Fluxo:0.74 m3/h |  |HA conectado    |
|Sem vazamentos  |  |Prob: 45.1%     |  |Valvula Aberta  |
+----------------+  +----------------+  +----------------+
```

While it is closed:

```
+----------------+
|HA conectado    |
|Valvula Fechada |
+----------------+
```

| Message | Meaning |
|---------|---------|
| `Fluxo` | flow |
| `Prob` | leakage level: at 100 % the watchdog closes the valve |
| `Sem vazamentos` / `Vazamento!` | no leakage / leakage detected |
| `HA conectado` / `desconectado` / `desativado` | Home Assistant (MQTT) connected / disconnected / disabled |
| `Valvula Aberta` / `Fechada` | valve open / closed |

The LED of the Nano is a heartbeat: it changes once per second. With the ENC28J60 it shares its pin (D13) with the network and flickers.

## Home Assistant

You need an MQTT broker (such as Mosquitto) and the [MQTT integration](https://www.home-assistant.io/integrations/mqtt/). Fluxoino then appears by itself under *Settings > Devices & services > MQTT*.

| Entity | Type | Description |
|--------|------|-------------|
| `flow_sensor` | sensor, L/min | water flow |
| `leakage_prob_sensor` | sensor, % | leakage level (100 % = the watchdog closes the valve) |
| `flow_switch` | switch | valve: **on = closed**, off = open |
| `flow_reset` | button | restarts the flow and leakage averages; does not move the valve |

> [!NOTE]
> The switch is **on when the water is closed**.

The entity ids depend on your Home Assistant version: `sensor.flow_sensor` or `sensor.fluxoino_flow_sensor`, for example. The examples below use the second form; check yours in the device page.

All entities become *unavailable* when fluxoino loses its connection. The watchdog does not depend on the network and keeps working.

### Broker with user and password

If your broker asks for a login (the Mosquitto add-on does), copy [fluxoino/secrets.example.h](fluxoino/secrets.example.h) to `fluxoino/secrets.h` and fill it in:

```cpp
// secrets.h
#define MQTT_USERNAME "your-user"
#define MQTT_PASSWORD "your-password"
```

- The build picks the file up by itself. Without it, fluxoino connects without a login.
- Git ignores `secrets.h`, so the password does not end up in the repository. Never write it in another file.
- User and password can have up to 50 characters in total.
- Create a user just for fluxoino: the connection is not encrypted, and the password can be read from the memory of the board. Keep it inside your home network.

### MQTT topics

`<id>` is the MAC address in lower case: `0020fa6e344a` by default.

| Topic | Direction | Content |
|-------|-----------|---------|
| `aha/<id>/avty_t` | from fluxoino | `online` / `offline` |
| `aha/<id>/flow_sensor/stat_t` | from fluxoino | flow, e.g. `12.3` |
| `aha/<id>/leakage_prob_sensor/stat_t` | from fluxoino | leakage level, e.g. `45.1` |
| `aha/<id>/flow_switch/stat_t` | from fluxoino | `ON` (closed) / `OFF` (open) |
| `aha/<id>/flow_switch/cmd_t` | to fluxoino | `ON` closes, `OFF` opens |
| `aha/<id>/flow_reset/cmd_t` | to fluxoino | any content |

## Usage examples

### Standalone watchdog (no network)

```cpp
// config.h
#define USE_HOME_ASSISTANT false
```

No Ethernet module, no libraries besides LiquidCrystal. Reset the Nano to reopen the valve.

### Flow meter only

```cpp
// config.h
#define USE_HOME_ASSISTANT false
#define USE_WATER_FLOW_VALVE false
```

### Remote valve that never closes by itself

```cpp
// config.h
#define CAN_CLOSE_WATER_FLOW false
```

The leakage level is still published, so an automation can decide.

### A more sensitive watchdog

Closes above 3 L/min on average, over a longer window:

```cpp
// config.h
#define LEAKAGE_THRESHOLD 0.1
#define LEAKAGE_INTEGRATION_WINDOW_SECONDS 1800
```

### Another flow sensor

For a sensor with 330 pulses per liter that goes up to 60 L/min:

```cpp
// config.h
#define PULSES_PER_LITER 330
#define MAX_FLOW_L_PER_MIN 60
#define LEAKAGE_THRESHOLD 0.15  // still 9 L/min
```

To calibrate, fill a container of known volume with the wiring test running (option 4), add up the pulses and divide them by the liters.

### Watching the samples on the serial monitor

```cpp
// config.h
#define DEBUG_MODE true
```

```
starting...
- pulses: 90 in 1000 ms, flow: 11.8 [L/min], 0.71 [m3/h], prob: 0.2%, valve: open
- pulses: 90 in 1000 ms, flow: 12.0 [L/min], 0.72 [m3/h], prob: 0.4%, valve: open
```

### Notification when the valve closes

```yaml
automation:
  - alias: "Water closed"
    triggers:
      - trigger: state
        entity_id: switch.fluxoino_flow_switch
        from: "off"
        to: "on"
    actions:
      - action: notify.notify
        data:
          title: "Fluxoino"
          message: "The water valve was closed."
```

### Slow leakage alert

Some water has been running for 2 hours without a pause:

```yaml
automation:
  - alias: "Slow water leakage"
    triggers:
      - trigger: numeric_state
        entity_id: sensor.fluxoino_flow_sensor
        above: 0
        for: "02:00:00"
    actions:
      - action: notify.notify
        data:
          message: "Water has been running for 2 hours."
```

### Closing the water when everybody leaves

```yaml
automation:
  - alias: "Close the water when away"
    triggers:
      - trigger: state
        entity_id: zone.home
        to: "0"
    actions:
      - action: switch.turn_on  # on = closed
        target:
          entity_id: switch.fluxoino_flow_switch
```

### Daily water consumption

Fluxoino reports a flow; Home Assistant can turn it into liters:

```yaml
sensor:
  - platform: integration
    source: sensor.fluxoino_flow_sensor
    name: water_volume
    unit_time: min
    method: left
    round: 1

utility_meter:
  daily_water:
    source: sensor.water_volume
    cycle: daily
```

### Dashboard card

```yaml
type: entities
title: Water
entities:
  - entity: sensor.fluxoino_flow_sensor
    name: Flow
  - entity: sensor.fluxoino_leakage_prob_sensor
    name: Leakage level
  - entity: switch.fluxoino_flow_switch
    name: Water closed
  - entity: button.fluxoino_flow_reset
    name: Restart averages
```

## Troubleshooting

| Symptom | What to check |
|---------|---------------|
| build error about `UIP_CONF_UDP` | [ENC28J60 library setting](#enc28j60-library-setting) |
| "Sketch too big" | library versions; disable the LCD or the valve if you do not use them |
| upload fails | the other *Processor* option (old / new bootloader), CH340 driver |
| `HA desconectado` | broker address, `DEVICE_IP_ADDRESS` free and in the same network, [user and password](#broker-with-user-and-password), wiring test option 1 |
| flow always 0 | signal on D2, 10 kΩ pull-up, wiring test option 4 |
| flow without water running | electrical noise: check the pull-up and keep the signal wire away from the valve wires |
| wrong flow | `PULSES_PER_LITER` ([calibration](#another-flow-sensor)) |
| the valve works backwards | the valve must be normally open |
| the valve closes during normal use | raise `LEAKAGE_THRESHOLD` ([table](#leakage-watchdog)) |
| the LCD lights up but shows nothing | contrast potentiometer |

## How it works

```
flow sensor --pulse--> interrupt: pulseCount++
                           |
main loop                  v
  +-> network: receive commands, send packets
  |   every second: read and clear the counter -> flow -> averages -> close the valve? -> publish, LCD
  +---------------------------------------------------------------------------------------------+
```

| File | Content |
|------|---------|
| [fluxoino/fluxoino.ino](fluxoino/fluxoino.ino) | hardware, network and main loop |
| [fluxoino/config.h](fluxoino/config.h) | settings |
| [fluxoino/secrets.example.h](fluxoino/secrets.example.h) | template for the broker login |
| [fluxoino/flow_monitor.h](fluxoino/flow_monitor.h) | flow and leakage maths |
| [fluxoino/format_decimal.h](fluxoino/format_decimal.h) | prints numbers without the floating point library |

**Concurrency.** The sensor interrupt runs at the same time as the main loop, and they share only the pulse counter:

- the counter is `volatile`, and is read and cleared in one step with interrupts off for a few microseconds;
- interrupts stay enabled the rest of the time. The clock (`millis()`) stops without them, and with it every network timeout;
- the main loop never waits for the next sample, so valve commands are served immediately;
- connecting to a broker that does not answer blocks the loop for some seconds (5 s with the ENC28J60, up to 15 s more if it accepts the connection but stays silent). The pulses are still counted meanwhile and divided by the real elapsed time, so the measurement stays right. The watchdog may act with that delay.

**Maths**, once per sample:

```
flow     = pulses x 60 / (PULSES_PER_LITER x seconds)              [L/min]
flowEWMA = flowEWMA + LAMBDA_EWMA x (flow - flowEWMA)              shown and published
average  = average + (seconds / window) x (flow - average)         0 while flowEWMA < 0.01 L/min
level    = 100 x average / trip level                              [%], at most 100
```

`1 L/min = 0.06 m³/h`

## Tests

The sketches also run on a PC, on a simulated board ([tests/](tests)): clock, interrupts, pins, EEPROM, LCD and Home Assistant entities. You need CMake and a C++17 compiler; GoogleTest is downloaded if it is not installed.

```sh
cmake -S tests -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

## Upgrading from 1.0.0

- **The watchdog now really closes the valve.** The old trip level was 54 L/min, more than the sensor can measure. The new one is 9 L/min: see the [table](#leakage-watchdog).
- The settings moved from `fluxoino.ino` to `config.h`, and `USE_WALTER_FLOW_VALVE` is now `USE_WATER_FLOW_VALVE`.
- The network library is now EthernetENC. The old one (`Ethernet.h`) does not support the ENC28J60. For a W5x00 module set `NETWORK_MODULE` to `NETWORK_W5X00`.
- The device has a fixed address instead of DHCP: set `DEVICE_IP_ADDRESS`.
- The leakage sensor is now a percentage, as documented; it used to publish an internal value. Home Assistant may ask what to do with its old statistics.
- Without Home Assistant, a reset reopens the valve.
- The entities and the meaning of the switch did not change.

## References

- [Hall flow sensor](http://www.nadielcomercio.com.br/blog/2015/10/14/sensor-de-fluxo-de-agua/) and [video](https://www.youtube.com/watch?v=TEp39b4EguQ)
- [solenoid valve circuit](http://www.nadielcomercio.com.br/blog/2015/09/10/controlando-uma-valvula-solenoide-de-um-arduino/)
- [LCD](http://labdegaragem.com/profiles/blogs/tutorial-lcd-com-arduino)
- [ArduinoHA](https://github.com/dawidchyrzynski/arduino-home-assistant), [EthernetENC](https://github.com/Networking-for-Arduino/EthernetENC)


## Author

- **[Jorge Albuquerque](mailto:quantamentalguy@gmail.com)**, Ph.D. [[LinkedIn](https://www.linkedin.com/in/jorgealbuquerque)] [[X](https://x.com/quantamentalguy)]
- GitHub: [fortalbrz/fluxoino](https://github.com/fortalbrz/fluxoino)


## License

This repository is licensed by type of file:

- **Source code** (including scripts, tests, build, CI and configuration files, and the code snippets in the documentation):
  [Apache License 2.0](LICENSE-APACHE).
- **Everything else** (documentation, texts, diagrams and images):
  [Creative Commons Attribution 4.0 International (CC BY 4.0)](LICENSE-CC-BY).

When you reuse or redistribute this project, keep the copyright notices, the [NOTICE](NOTICE) file and the attribution
to the author with a link to this repository. [REUSE.toml](REUSE.toml) maps every file to its license.
 
