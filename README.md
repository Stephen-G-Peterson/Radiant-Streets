# Radiant Streets

**Smart miniature traffic lights that detect cars and hand off to the next light over a wireless link**

Texas State University · EE Senior Design · 2026
🏆 **Industry Choice Best Project Award**, TXST EE Senior Design Day

![Two Radiant Streets lights](media/hero.jpg)

## What it is

Texas State commissioned Radiant Streets for its autonomous-vehicle teams. Current and future teams use the lights on a scale street to train their robots to obey real traffic signals.

Each light is an ESP32 running OpenPLC. It sits over an intersection and drives red/yellow/green signals for both directions. It also senses arriving and departing cars with eight time-of-flight sensors. When a car leaves one light heading toward the next, the lights pass a wireless "car coming" message so the next light can turn green before the car arrives.

![System block diagram](media/block-diagram.png)
*Both lights run the same firmware, so hand-offs work in both directions. Each light's own sensors also feed its Light Logic.*

## Demo

The autonomous test bot drives under both lights.


https://github.com/user-attachments/assets/95e05b5b-1d38-4d11-af0c-c43b42772467



## Results

| | Measured |
|---|---|
| Light-to-light hand-off latency | **17.5 ms** median, ≤ 41 ms max (24/24 delivered) |
| Wireless packet loss | **0 of 22,024** packets over 106 min |
| Car detection (8×8 cm objects) | **39/40** across four colors |
| Integration tests at Final Design Review | All passed: hand-off 10/10, single detection, and no hand-offs sent for east/west exits |

## My role

I was one of three engineers on the team. I designed, built, and tested these subsystems:

**Car Detection** ([`Car_Detection.cpp`](Radiant_Streets_OpenPLC_Project/pous/function-blocks/Car_Detection.cpp))
- 8 VL53L0X sensors on one I²C bus, each given its own address at boot by sequencing its XSHUT enable pin
- Calibrates the empty road at power-up, so detection works regardless of each sensor's mounting height and angle
- Debounce and hysteresis to stop noisy readings from triggering false departures
- Reports a failed or disconnected sensor as FAIL instead of "car present"

**Wireless Communication** ([`Communication.cpp`](Radiant_Streets_OpenPLC_Project/pous/function-blocks/Communication.cpp), [`ESP_NOW_RCV.ino`](ESP_NOW_RCV/ESP_NOW_RCV.ino))
- ESP-NOW peer-to-peer link between lights, with no router or campus Wi-Fi needed
- Rewrote the sender to be event-driven. That cut hand-off delay from up to ~550 ms to a 17.5 ms median and fixed missed short departures.
- One firmware image for both lights; each light identifies itself by MAC address

**Test Tools** ([`pc/`](pc/))
- Python/Tkinter HMI that shows both lights live and logs every test run
- Log parser that turns runs into reports: detection scores, packet loss, latency, and sensor health
- Wrote the team's detection and communication test procedures and ran the verification tests

![Sensors mounted under the frame](media/side-view-sensors.jpg)

## Team

| Member | Subsystems |
|---|---|
| **Stephen Peterson** | Car Detection, Communication, HMI and test tools |
| Marko Milosevic | Light Logic (OpenPLC program `main.fbd`), Power |
| Alex Conti | PCB, Physical Structure, Project Manager |

Faculty advisor and sponsor: Jeffrey Stevens, Texas State University

## Repository

```
Radiant_Streets_OpenPLC_Project/   OpenPLC project flashed to both lights
  pous/function-blocks/            Car_Detection.cpp, Communication.cpp
  pous/programs/main.fbd           Signal timing logic (Marko Milosevic)
ESP_NOW_RCV/                       Monitor ESP32 sketch (test equipment)
pc/                                HMI and log parser (Python)
docs/SETUP.md                      Full setup, flashing, and troubleshooting guide
media/                             Photos, diagram, demo video
```

**Built with:** ESP32 · OpenPLC · C++ · ESP-NOW · VL53L0X · Python (Tkinter, pandas, matplotlib)

To build and run it, see **[docs/SETUP.md](docs/SETUP.md)**.
