# Setup and installation

## 1. Requirements

- Raspberry Pi Pico VS Code extension with Pico SDK 2.3.1 (also provides the
  toolchain, CMake and Ninja)
- Git
- Python 3 with Tkinter (only to record waypoints)
- Zumo 2040 robot, Pico 2 W, two MCP2515 CAN modules (8 MHz crystal) and a
  MAX4466 microphone

## 2. Get the code

```sh
git clone https://github.com/jpgtzg/EmbebidosPololu2040.git
cd EmbebidosPololu2040

# FreeRTOS, used by RaspberryPiIntegrated
git submodule update --init RaspberryPiIntegrated/FreeRTOS-Kernel

# Pololu library, used by ZumoFollower
git clone https://github.com/pololu/zumo-2040-robot.git zumo-2040-robot
git -C zumo-2040-robot checkout a530761b51241c4bd23a95b4065b5d113c7f6a23
```

## 3. Wiring

| MCP2515 | Pico 2 W | Zumo 2040 |
|---|---|---|
| SO (MISO) | GP16 | GP0 |
| CS | GP17 | GP1 |
| SCK | GP18 | GP2 |
| SI (MOSI) | GP19 | GP3 |
| INT | GP20 | GP28 |

- Connect the two modules CANH to CANH and CANL to CANL (500 kbps).
- Microphone output goes to GP26 on the Pico 2 W.
- With a 16 MHz crystal, change the `CNF` values in `mcp2515.c` in both projects.

## 4. Configure the network

Set `WIFI_SSID` and `WIFI_PASSWORD` in `RaspberryPiIntegrated/localisation.c`.

The vision PC, the Pico 2 W and the device that opens the web page must be on
that network. The vision PC broadcasts JSON over UDP port 5000; the robot marker
is id 13.

## 5. Build

In VS Code, select the project with **Switch Pico Project** and press
**Compile**. Do this for `RaspberryPiIntegrated` and `ZumoFollower`.

From a terminal (with CMake, Ninja and the SDK available):

```sh
cmake -S RaspberryPiIntegrated -B RaspberryPiIntegrated/build -G Ninja
ninja -C RaspberryPiIntegrated/build

cmake -S ZumoFollower -B ZumoFollower/build -G Ninja
ninja -C ZumoFollower/build
```

## 6. Flash

For each board, hold **BOOTSEL** while plugging it in and copy the `.uf2` file to
the drive that appears.

| Board | File |
|---|---|
| Pico 2 W | `RaspberryPiIntegrated/build/RaspberryPiIntegrated.uf2` |
| Zumo 2040 | `ZumoFollower/build/ZumoFollower.uf2` |

Serial output is on USB at 115200.

## 7. First run

1. Power the Zumo. A blinking yellow LED means the CAN self-test is failing.
2. Start the vision PC.
3. Power the Pico 2 W and **keep quiet** while the microphone calibrates (2 s
   after it starts listening).
4. Read the Pico's address from its serial output and open `http://<ip>/`.
5. Check that the page shows CAN acknowledged and the robot on the field.
6. Choose a mode. **The robot drives by itself to the start point**, so clear the
   board. **STOP ROBOT** on the page, or button A on the Zumo, stops it.

| Mode | Behaviour |
|---|---|
| Waypoints | goes to P1 and drives one lap |
| Waypoints + mic | goes to P1 and repeats laps; 1000 Hz (A) forward, 1500 Hz (B) reverse |
| Gray circle | goes to the white corner and waits for **Run arc** |

## 8. Adapting to another field

| What | Where |
|---|---|
| Route waypoints and gray-circle start point | `ZumoFollower/waypoints.c` |
| Gray square position and size, sensor offset | `ZumoFollower/circle.c` |
| Field image and its scale | `RaspberryPiIntegrated/web/` |

To record waypoints:

```sh
python3 WaypointRecorder/waypoint_recorder.py
```

Place the robot on each point, record it, and paste the rows into `waypoints.c`.
Set `WP_COUNT` in `ZumoFollower/waypoints.h` to the number of rows, then rebuild.
See `WaypointRecorder/README.md` for details.
