# Radiant Streets traffic lights: setup and maintenance

Senior Design project E2.05, Texas State University. Written for the sponsor hand-off (December 2026) and adapted for this repository.

This repository has everything needed to rebuild, reflash, monitor and test the two traffic lights. It is written for someone who has not seen the code before. If something stops working, start with [Troubleshooting](#troubleshooting).

---

## Contents

| Item | What it is | Runs on |
|---|---|---|
| `Radiant_Streets_OpenPLC_Project/` | OpenPLC Editor project for the traffic lights: the signal logic (`pous/programs/main.fbd`) and two C/C++ function blocks, `Car_Detection.cpp` (the 8 distance sensors) and `Communication.cpp` (the radio). Build output (`build/`) isn't included: OpenPLC Editor creates it when you build. | Both traffic-light ESP32s (the same program goes on both) |
| `ESP_NOW_RCV/ESP_NOW_RCV.ino` | Monitor sketch: receives the lights' status over the radio and prints it to the PC over USB. | A third ESP32, plugged into the PC |
| `pc/Radiant_Streets_Traffic_Light_HMI.py` | PC program (HMI): live view of both lights, saves test logs. | Windows PC, Python 3 |
| `pc/radiant_parse.py` | Turns saved test logs into reports (tables and charts). | Windows PC, Python 3 |

---

## How the system works

```
  Light 0 (southern)  <------ hand-off messages ------>  Light 1 (northern)
          |                                                     |
          +----------------> status packets <-------------------+
                                    |
                              Monitor ESP32
                                    |  USB serial, 115200 baud
                                    v
              PC: HMI  -->  CSV test logs  -->  radiant_parse.py  -->  reports
```

- **Each light** is a Freenove ESP32-WROOM development board running an OpenPLC program every 20 ms. It drives red/yellow/green lamps for the North-South and East-West approaches and reads 8 VL53L0X time-of-flight distance sensors: one arrival and one departure sensor on each of the four approaches.
- **Car detection.** At power-up each light measures the empty road under every sensor. After that, a sensor "sees a car" when it reads at least 5 cm closer than that empty-road distance.
- **Hand-off between lights.** The lights talk directly over ESP-NOW (ESP32-to-ESP32 radio; no Wi-Fi router needed). When a car leaves light 0 heading north, light 1 is told a car is coming (its *NS Secondary Arrival*) so it can give North-South a green. A car leaving light 1 heading south does the same for light 0. Only North-South hand-offs are used.
- **Telemetry.** Each light also sends a 32-byte status packet to the monitor every time a status or lamp bit changes, and at least every 100 ms. The monitor prints one text line per packet; the HMI displays and logs those lines.
- **Identity by MAC address.** The boards are recognised by their MAC addresses, which are written into `Communication.cpp`. Because of this the same compiled program goes on both lights: each one works out which light it is from its own MAC.

| Board | MAC address | Role |
|---|---|---|
| Light 0 | `MACList[0]` in `Communication.cpp` | southern light |
| Light 1 | `MACList[1]` in `Communication.cpp` | northern light |
| Monitor | `MonitorMAC` in `Communication.cpp` | receives status, plugged into the PC |

This repository ships placeholder addresses (`00:00:00:00:00:01`, `00:00:00:00:00:02`, `00:00:00:00:00:03`). Put your own boards' MAC addresses in `Communication.cpp` before flashing: see [Replacing a board](#replacing-a-board) for how to read them.

---

## What you need

**Hardware**
- The two traffic-light boards with their sensors, lamps and power supplies.

> **The lights use the Freenove ESP32-WROOM dev board.** Its header pin layout is different from other ESP32 dev boards (such as Espressif's DevKitC or the DOIT DevKit). Every pin in this README is a **GPIO number**, not a position on the header: find it by the GPIO label printed on the Freenove board or on Freenove's pinout diagram. If you ever replace a light with a different ESP32 board, the GPIO numbers stay the same but they will sit in different places, so rewire by GPIO label, not by copying the old wiring position for position.
- A third ESP32 dev board for the monitor (its MAC goes in `MonitorMAC`), or any ESP32 dev board if you update the firmware as described under [Replacing a board](#replacing-a-board).
- USB cables that carry data (some cables only charge).

**Software** (all free, Windows)

| Software | Used for | Notes |
|---|---|---|
| [OpenPLC Editor v4](https://github.com/Autonomy-Logic/openplc-editor/releases) | Building and uploading the traffic-light program | The project was built with OpenPLC runtime 4.2.7 and ESP32 Arduino core 4.0.0, so editor **v4.2.7** is the safest match. Newer v4 versions should also work; if one won't build the project, install 4.2.7. ESP32 support is a separate board package, **com.openplc.espressif**, installed from inside the editor (Setup step 1). |
| [Arduino IDE 2](https://www.arduino.cc/en/software) | Uploading the monitor sketch, installing the sensor library | Install **esp32 by Espressif Systems** in Boards Manager and **Adafruit_VL53L0X** in Library Manager. |
| [Python 3](https://www.python.org/downloads/) | HMI and parser | Tick *Add python.exe to PATH* in the installer. Tkinter (used by the HMI) comes with it. |
| Python packages | | `python -m pip install pyserial pandas numpy matplotlib` |

---

## Setup

### 1. Flash the traffic lights

1. Install the **Adafruit_VL53L0X** library: Arduino IDE → *Tools → Manage Libraries* → search "Adafruit VL53L0X" → *Install*.
2. Open OpenPLC Editor and open the folder `Radiant_Streets_OpenPLC_Project` (the one that contains `project.json`).
3. **Install the ESP32 board package (once per PC).** A fresh install of the editor can't build for ESP32 until this is done.
   1. In the project tree on the left, open **Device → Configuration**.
   2. Under *Board Settings*, open the **Device** list and click **+ Install additional boards...** at the bottom of it.
   3. The *Package Manager* opens. On the **Browse Catalog** tab, install **com.openplc.espressif** (we used v1.1.1). It then shows under **Installed**.
4. Back in **Device → Configuration**, check that *Device* is set to **ESP32 WROOM**. It is saved in the project, and it is the right setting for the Freenove ESP32-WROOM board.
5. Plug in light 0 by USB and pick its COM port in the communication port box on the same page (the ⟳ button refreshes the list). The project remembers COM3 from our PC; yours will probably differ. Then build and upload.
6. Plug in light 1 and upload the same project again. Nothing needs to change between the two lights.
7. The editor reads libraries from the same folder as the Arduino IDE (`Documents\Arduino\libraries`), so step 1 is all it needs. If the build fails with `Adafruit_VL53L0X.h: No such file or directory`, check that an `Adafruit_VL53L0X` folder is in `Documents\Arduino\libraries`.

> **Power up with the road clear.** For about the first 2 seconds after power-up or reset, each light measures the empty road under every sensor. Anything sitting under a sensor during that time becomes "the road", and that sensor will not detect properly until the light is reset again.

### 2. Flash the monitor

1. Arduino IDE → *Tools → Board → Boards Manager* → install **esp32 by Espressif Systems**.
2. Open `ESP_NOW_RCV/ESP_NOW_RCV.ino` (Arduino needs the sketch inside a folder with the same name).
3. *Tools → Board → esp32 → ESP32 Dev Module*, *Tools → Port* → the monitor's port, then *Upload*.
4. Open *Tools → Serial Monitor* at **115200 baud**. Every 10 s the monitor prints `# monitor: MAC <its address>`. That address must match `MonitorMAC` in `Communication.cpp`, or the lights won't send to it.
5. Close the Serial Monitor before starting the HMI. Only one program can use a COM port at a time.

### 3. Live view and test logs (HMI)

1. Plug the monitor into the PC and power both lights.
2. Run `python pc/Radiant_Streets_Traffic_Light_HMI.py`.
3. Pick the monitor's COM port and click **Connect**. A panel appears for each light as soon as it is heard, marked **live** in green. The monitor's MAC line shows at the right end of the *Test* row.

Each light's panel shows its uptime, packet counters, active axis, the 8 status bits, the lamp colours for each approach and the 8 sensor distances in cm. A distance of **800.0** means no valid reading right now. **FAIL** means the sensor isn't working (see [Troubleshooting](#troubleshooting)). *Recv / Exp / Loss* count the hand-off messages this light received from the other light against the number the other light says it sent.

**Saving a test log.** Connecting only shows live data; nothing is saved until you start a test.

1. Choose the test in the two *Test* dropdowns (for example *Communication → Latency test*). The choice names the log file, and the parser uses that name to decide which analysis to run.
2. Wait until **both** lights show *live*.
3. Click **Start test**, run the test, then click **Stop test**.

Logs are saved to `Documents\PLC-Logs`:
- `<test name>_traffic_log_<date>_<time>.csv`: one row per second.
- the same name ending in `_raw.csv`: every packet, used for timing (latency, passes). Keep it next to the main log.

Extra buttons appear for each test:

| Test | What to set while it runs |
|---|---|
| Size test | Object size and colour, and the light and sensor it sits under. Press **Car moving** while you move it. |
| Distance test | Distance, lane position, and the light and sensor. Press **Car moving** while you move the car. Picking the next sensor ends "Car moving". |
| Passthrough test | Press **Mark pass** as each pass starts. |
| Link robustness test | The condition (Baseline / Blocked / Interference / Range) and, optionally, the distance between the lights in metres. Both can change mid-run. |
| Latency test | Nothing. The live readout shows each hand-off time. |
| Packet volume test | Nothing. Let it run. |

**Trial run:** click it before *Stop test* and the log is saved with a `TRIAL_` prefix. The parser skips those unless asked.

**Lights ▾** hides or shows panels. Hidden lights are still logged.

### 4. Reports from test logs (parser)

From a Command Prompt in the repository folder:

```
python pc/radiant_parse.py "%USERPROFILE%\Documents\PLC-Logs\*.csv" -o results
```

(In PowerShell, write `$env:USERPROFILE` instead of `%USERPROFILE%`.)

For each log you get `results\<log name>\report.md` with tables and an "Actual Result" line, plus CSV tables and PNG charts. `results\all_runs.csv` summarises every log in one table.

Useful options:

| Option | Default | Meaning |
|---|---|---|
| `--include-trials` | off | Also parse `TRIAL_` logs |
| `--window` | 25 | Seconds allowed for a green after an arrival |
| `--pass-pct` | 50 | % of rows a status bit must be set for a spot to count as detected |
| `--delta-cm` | 5 | Drop below the empty-road reading that counts as the sensor seeing something |
| `--settle` | 1 | Rows skipped after each move of the car |
| `--loss-req` | 0.1 | Packet-loss requirement in %, drawn on the link chart |
| `--latency-window` | 5 | Seconds before a hand-off counts as missed |
| `--pass-window`, `--pass-pre` | 60, 3 | Time window around each *Mark pass* press |

Run `python pc/radiant_parse.py -h` for the full list.

---

## Making changes

The two C/C++ blocks (`Car_Detection`, `Communication`) and the signal diagram (`main.fbd`) are all edited in OpenPLC Editor. After any change, **upload to both lights**: they must run the same program.

### Replacing a board

**Find the new board's MAC address.** Either:
- upload the monitor sketch to it and read the `# monitor: MAC ...` line in the Serial Monitor, or
- on a board that already has the light program, open the Serial Monitor at 115200 and press the board's reset (EN) button. Look for `ESP32 MAC Address: ...`.

**Replacing a light:** in `Communication.cpp`, edit

```cpp
String MACList[] = {"00:00:00:00:00:01", "00:00:00:00:00:02"};
```

The first entry is light 0 (southern), the second is light 1 (northern). Write the MAC in **UPPERCASE with colons**, exactly as the board prints it, because the comparison is an exact text match. Then upload to both lights.

**Replacing the monitor:** in `Communication.cpp`, set

```cpp
String MonitorMAC = "00:00:00:00:00:03";
```

to the new monitor's MAC (upper or lower case both work here) and upload to both lights. The monitor sketch itself needs no changes.

**Swapping which light is south and which is north:** swap the two `MACList` entries and upload to both lights. The hand-off directions follow the light number, not the board.

> A light whose MAC is not in `MACList` still runs its own signals, but it sends and receives nothing. On its USB serial it repeats `STOP SOMETHING WENT WRONG` / `Unknown MAC address`.

### Settings in the code

| To change | File | Setting | Now |
|---|---|---|---|
| How much closer than the empty road counts as a car | `Car_Detection.cpp` | `DETECTION_DELTA_MM` | 50 (5 cm) |
| Readings taken for the empty-road calibration at power-up | `Car_Detection.cpp` | `CALIBRATION_SAMPLES` | 20 (one every 50 ms) |
| Time without a valid reading before a sensor is reported FAIL | `Car_Detection.cpp` | `SENSOR_TIMEOUT_MS` | 2000 ms |
| Sensor I2C pins | `Car_Detection.cpp` | `SDA_PIN`, `SCL_PIN` | 21, 22 |
| Status send rate when nothing changes | `Communication.cpp` | `HEARTBEAT_MS` | 100 ms |
| Shortest gap between sends when bits change | `Communication.cpp` | `MIN_GAP_MS` | 20 ms |
| Shortest time a received hand-off stays on | `Communication.cpp` | `SECONDARY_HOLD_MS` | 500 ms |
| Drop a hand-off if the other light goes silent for | `Communication.cpp` | `LINK_TIMEOUT_MS` | 1000 ms |
| Print every send to USB serial (debugging only; slows the program) | `Communication.cpp` | `COMM_DEBUG` | 0 (off) |
| Lamp and sensor-enable pins | `devices/pin-mapping.json` (the editor's pin mapping) | | see [Reference](#reference) |
| PLC cycle time | Project task settings (`task0`) | | 20 ms |

### Signal timing (main.fbd)

The timer presets are the `T#...` constants wired into the timers in the diagram.

| What | Now | Timer |
|---|---|---|
| All-red between phases | 2 s | `TOF0` |
| Green, normal | 10 s | `TOF1` (preset chosen by two `SEL` blocks) |
| Green, extended when a car arrives on the approach that has the green | 15 s | same |
| Green, cut short when the other direction is waiting and this approach is clear | 3 s | same |
| Yellow | 3 s | `TOF2` |
| How long the green approach must stay clear before it is cut short | 3 s | `TON2` (North-South green), `EW_Minimum` (East-West green) |
| Longest an East-West request waits before East-West is served next | 60 s | `TON_EW_WAIT` |

### The status packet (change both sides or neither)

The 32-byte status packet is defined twice, as `raw_data_struct` in `Communication.cpp` and as `raw_data_struct` in `ESP_NOW_RCV.ino`. The two must stay identical: same types, same order. If they differ, the monitor throws every packet away and prints `# monitor: dropped=0 badlen=<growing number>`. If you add fields, also update the monitor's `printPacket` line and `parse_telemetry_line` in the HMI.

### HMI and parser settings

At the top of `pc/Radiant_Streets_Traffic_Light_HMI.py`:

| Setting | Now | Meaning |
|---|---|---|
| `NEIGHBORS` | `[(0, "south", 1)]` | Light 0 is south of light 1. Used for panel labels and the live latency readout. |
| `LIGHT_NAMES` | `{0: "southern", 1: "northern"}` | Name shown beside each light number |
| `LOG_DIR` | `Documents\PLC-Logs` | Where test logs are saved |
| `NO_SIGNAL_AFTER_S` | 3.0 | Seconds of silence before a light is marked "no signal" |

The Distance test's fixed distances are `self.distance_choices` (0, 10, 20, 30 cm).

`radiant_parse.py` assumes exactly two lights, light 0 (south) and light 1 (north): see `LIGHTS`, `ADJACENT` and `HANDOFF_DEP_BIT` near the top. Change those if the layout changes.

---

## Troubleshooting

| Symptom | Likely cause | What to do |
|---|---|---|
| HMI won't connect ("Access is denied" / "could not open port") | Another program has the COM port (Arduino Serial Monitor, a second HMI) | Close the other program, unplug and replug the monitor, then Connect. |
| Connected, but no light panels appear | Monitor not running the right sketch, monitor MAC doesn't match `MonitorMAC`, or the lights are off | Check the MAC shown at the right of the *Test* row against `MonitorMAC`. Look in the window you started the HMI from for `# monitor:` messages. Reflash the monitor (Setup step 2). |
| `# monitor: ... badlen=` keeps growing | The monitor sketch and the lights' packet format don't match | Use the `ESP_NOW_RCV.ino` from this repository; see [The status packet](#the-status-packet-change-both-sides-or-neither). |
| Only one light appears | That light is off, its MAC isn't in `MACList`, or it's out of radio range | Open the Serial Monitor on that light (115200) and press reset. `Unknown MAC address` means see [Replacing a board](#replacing-a-board). |
| Panel says "no signal for N s" | The light stopped sending | Check its power and connectors. |
| Uptime jumps back to zero | The light restarted | Check the power supply and connectors. The chip's brown-out reset is turned off in the firmware, so supply dips can also show up as glitches (odd readings, sensor FAILs) instead of clean restarts. |
| A sensor shows FAIL | The sensor didn't start at power-up, or it gave no valid reading for 2 s (wiring, connector, its enable/XSHUT pin, or it doesn't see the road) | Check the sensor's wiring. Then **reset the light**: sensors are only started at power-up. |
| A sensor shows 800.0 cm | No valid reading at this moment (nothing in range, or something closer than about 3 cm) | Normal for a moment. If it lasts, it turns into FAIL. |
| Cars aren't detected, or a sensor always "sees" a car | Something was under the sensor at power-up, so the empty-road reading is wrong | Clear the road and reset the light. Dark, matte objects reflect little infrared and are harder to detect. |
| No hand-off to the other light | The other light isn't heard (*Recv* not increasing), the car left east or west (only North-South hand-offs exist), or the two lights have different `MACList`s | Check both panels are *live* and *Recv* is counting. Make sure both lights have the same program. |
| Packet loss % keeps rising | Range, obstruction or interference between the lights | Move the lights closer, or clear the line of sight. Run a *Link robustness test* to measure it. |
| OpenPLC Editor: **ESP32 WROOM** isn't in the *Device* list, or the build says the board isn't installed | The ESP32 board package isn't installed on this PC | Install **com.openplc.espressif** via *Device → Configuration → Device list → + Install additional boards...* (Setup step 1). |
| Upload fails ("Failed to connect", "Wrong boot mode") | The board didn't enter download mode, or another program has the port | Close the HMI and Serial Monitor. Hold the board's **BOOT** button while the upload says "Connecting...". |
| Parser: `SKIPPED ... KeyError: 'L0_StatusBits'` | Only one light was live when *Start test* was pressed, so the log has no columns for the other | Re-run with both lights showing *live* before *Start test*. |
| Parser: `SKIPPED ... is open in another program` | A log or result file is open in Excel | Close it and run again. |
| Parser: "No `_raw.csv` beside this log" | The raw log was moved or deleted | Keep each `_raw.csv` in the same folder as its main log. |

---

## Reference

### Pins (both lights)

These are ESP32 GPIO numbers. On the Freenove ESP32-WROOM board, go by the GPIO labels printed beside the header pins, not by pin position (see [What you need](#what-you-need)).

| Signal | GPIO |
|---|---|
| NS red / yellow / green | 32 / 33 / 25 |
| EW red / yellow / green | 26 / 27 / 14 |
| Sensor I2C SDA / SCL (all 8 sensors share it) | 21 / 22 |

| Sensor | XSHUT (enable) GPIO | I2C address |
|---|---|---|
| North arrival | 13 | 0x30 |
| North departure | 23 | 0x31 |
| East arrival | 19 | 0x32 |
| East departure | 18 | 0x33 |
| South arrival | 5 | 0x34 |
| South departure | 17 | 0x35 |
| West arrival | 16 | 0x36 |
| West departure | 4 | 0x37 |

At power-up the sensors are switched on one at a time with their XSHUT pins, and each is given its own I2C address.

### Monitor output (one line per packet)

```
$,ms,light,status,color,arrN,arrE,arrS,arrW,depN,depE,depS,depW,recv,exp,mon_ms
```

| Field | Meaning |
|---|---|
| `ms` | The light's own clock (ms since it started) when it sent the packet |
| `light` | 0 = southern, 1 = northern |
| `status`, `color` | Bit fields, written in decimal (tables below) |
| `arrN` … `depW` | Sensor distances in mm. 8000 = no valid reading; 65535 = sensor FAIL. |
| `recv`, `exp` | Hand-off messages received from the other light, and how many it says it sent (`recv` is -1 until the first one) |
| `mon_ms` | The monitor's clock when the packet arrived (one clock for both lights; used to time hand-offs) |

Lines starting with `#` are messages from the monitor itself.

**Status bits**

| Bit | Meaning |
|---|---|
| 7 | NS Secondary Arrival: hand-off received from the other light |
| 6 | EW Secondary Arrival (always 0: no East-West hand-offs) |
| 5 / 4 / 3 / 2 | North / East / South / West departure sensor sees a car |
| 1 | NS Primary Arrival: this light's north or south arrival sensor sees a car |
| 0 | EW Primary Arrival: this light's east or west arrival sensor sees a car |

**Colour bits**

| Bit | Meaning |
|---|---|
| 0 / 1 / 2 | Green / yellow / red, for the active direction |
| 3 | Active direction (DIR): 0 = North-South, 1 = East-West |
| 4 | Always 1: marks this firmware's send-on-change behaviour (the parser uses it) |
