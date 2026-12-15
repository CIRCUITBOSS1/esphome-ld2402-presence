# Mellow Presence: HLK-LD2402 radar for ESPHome

[![Validate, build and test](https://github.com/CIRCUITBOSS1/esphome-ld2402-presence/actions/workflows/validate.yml/badge.svg)](https://github.com/CIRCUITBOSS1/esphome-ld2402-presence/actions/workflows/validate.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Made for ESPHome](https://img.shields.io/badge/made%20for-ESPHome-000000?logo=esphome)](https://esphome.io/)

<p align="center">
  <img src="enclosure/presence_shell_front.png" alt="Mellow Presence on its stand" width="45%">
  <img src="enclosure/presence_shell_inside.png" alt="Inside the head: the radar behind the front wall, the ESP32-C6 Super Mini below the lid" width="45%">
</p>
<p align="center"><em>The printable case, rendered from the FreeCAD model. Right: lid off, radar (green) behind the front wall, ESP32-C6 Super Mini (blue).</em></p>

A room presence sensor: an **ESP32-C6** and a Hi-Link **HLK-LD2402** 24 GHz radar, running
**ESPHome**. It tells Home Assistant whether someone is in the room (also when they sit still),
whether they are moving, and how far away they are. One button teaches the radar the empty room.

ESPHome has no built-in component for this radar, so the driver is written here: plain C++,
non-blocking, tested against a model of the radar built from the manufacturer's manual, and on a real LD2402.

## Features
- **Presence, movement and distance:** Presence (moving or still), Moving, State (Clear / Moving / Still) and Distance
- **One-button calibration:** a 10 s countdown to leave the room, progress in %, a warning if something moved. The result is stored in the radar.
- **Settings from Home Assistant:** detection range (0.7 to 10 m) and clear delay, sent to the radar at every start, so a replaced radar picks them up
- **Never blocks:** every command is sent and its answer awaited with a time limit (0.6 s, three tries) while everything else keeps running
- **Diagnostics:** radar status in plain words, signal strengths, radar firmware, a "radar problem" alarm when it stops answering, supply noise from the radar's own self-test
- **Reusable:** the radar is one package, `common/mellow-ld2402.yaml`, that can be pulled into any ESPHome device
- **Printable case:** a small stand with a tilting head, for a shelf or a wall. STLs, STEP and the FreeCAD source are included.
- **Tested in CI:** every push builds the firmware and runs 64 driver checks against the radar model

## Status
| | |
|---|---|
| Tested | A real HLK-LD2402: it works. The driver also runs against a model of the radar written from the manual (64 checks on every push), and the firmware builds with ESPHome 2026.11. |
| Not tested yet | A printed case. Printed one? Please open an issue with your results. |

## Hardware
| Part | Notes |
|---|---|
| ESP32-C6 Super Mini | The case and the default pins are made for it. Other ESP32-C6 boards work with other pins (see below) but don't fit the case. |
| Hi-Link HLK-LD2402 | 24 GHz radar. A 3.3 V part (3.0 to 3.6 V), **not 5 V** |
| For the case | 2x M3 screw (16 and 18 mm) with nuts, see [Case](#case) |

### Wiring
The radar has five pads: `V  IO  G  T  R`.

| Radar pad | ESP32-C6 | Note |
|---|---|---|
| V | 3V3 | **Not 5 V** |
| G | GND | |
| T | GPIO6 | the radar talks, the ESP32 listens |
| R | GPIO7 | the ESP32 talks, the radar listens |
| IO | - | not used |

These are the pins `mellow-presence-c6.yaml` uses; on the Super Mini both are on the edge header.
On a Seeed XIAO ESP32-C6, use GPIO23 (D5) for T and GPIO22 (D4) for R instead: change
`radar_rx_pin` / `radar_tx_pin` at the top of the file.

Put it 1.5 to 2 m up, facing the room, with nothing metal in front: on a shelf, or with the
base screwed to a wall. Keep it away from fans and curtains where you can; a turning fan looks
like movement to any radar.

## Case
A small stand designed in FreeCAD for the ESP32-C6 Super Mini and the HLK-LD2402. The radar
stands behind a 1.2 mm front wall, the board lies under the lid with its USB-C port in an opening
at the back, and the head tilts on an M3 hinge (12° up as drawn). The column turns on the base
until its screw is tightened.

| File | Part | How to print |
|---|---|---|
| `enclosure/presence_base.stl` | base, 60 mm across | as exported, flat side down |
| `enclosure/presence_neck.stl` | column with the hinge fork, 61 mm tall | as exported, standing up; a brim helps |
| `enclosure/presence_head.stl` | head, 25 x 25 x 35 mm with the lid on | on its front face (the end without the USB opening), with support under the hinge lug |
| `enclosure/presence_lid.stl` | lid | as exported, outer face down |

All four meshes are closed (watertight). `enclosure/MellowPresenceShell.FCStd` is the FreeCAD
source and `enclosure/MellowPresenceShell_assembly.step` the assembled case for other CAD programs.

- **Hardware:** an M3 x 16 mm screw and nut for the hinge, an M3 x 18 mm screw and nut for the base (16 to 20 mm fits). Two 4.2 mm holes, 40 mm apart, take screws to fix the base to a shelf or a wall.
- **Filament:** plain PLA or PETG. The radar looks through the front wall, so no metal- or carbon-filled filament for the head.

**Assembly**
1. Slide an M3 nut into the slot near the foot of the column. Stand the column on the base and screw it on from below with the 18 mm screw; turn it to face the room before you tighten it.
2. Push the radar into the ribs behind the front wall, antenna side facing the front.
3. Wire it to the Super Mini (see [Wiring](#wiring)) and lay the board on its posts, USB-C port in the opening at the back. Press the lid on.
4. Put an M3 nut into the hex pocket at the top of the column, slide the head's lug into the fork and fit the 16 mm screw. Tighten it until the head holds its tilt.

The main sizes live in the `Params` spreadsheet of the FreeCAD file: radar and board size, wall
thickness, fit clearance, tilt angle, screw and nut sizes. Change them there and the model follows.

## Quick start
```bash
pip install esphome
git clone https://github.com/CIRCUITBOSS1/esphome-ld2402-presence.git
cd esphome-ld2402-presence
cp secrets.example.yaml secrets.yaml   # then fill it in
esphome run mellow-presence-c6.yaml
```
- The first flash goes over the board's USB port. Later updates go over Wi-Fi.
- Home Assistant finds the sensor by itself (Settings > Devices & services > ESPHome). The key it asks for is `mellow_api_key` from your `secrets.yaml`.
- On Windows, keep the folder in a path **without spaces**: the ESP-IDF build does not cope with them.

### In your own device
Copy the `common/` folder next to your config and add:
```yaml
substitutions:
  radar_rx_pin: GPIO23   # <- radar pad T
  radar_tx_pin: GPIO22   # -> radar pad R
packages:
  radar: !include common/mellow-ld2402.yaml
```
`mellow-presence-c6.yaml` is a complete example.

## What you get in Home Assistant
| Name | What it means |
|---|---|
| Presence | someone is in the room, moving or still |
| Moving | someone is moving right now |
| State | Clear / Moving / Still |
| Distance | how far the person is, in metres (empty when nobody is there) |
| Radar status | one line: what the radar is doing and what to do next |
| Detection range | how far the radar looks, 0.7 to 10 m |
| Clear delay | how long after the last sign of someone the room counts as empty |
| Calibrate (empty room) | teaches the radar the empty room |
| Calibration sensitivity | High / Normal / Low, used by the next calibration |
| Motion signal, Still signal | strongest echo the radar sees, in dB (for tuning) |
| Radar problem | the radar stopped answering |
| Radar supply noise | the radar's own self-test says its 3.3 V supply is noisy |
| Radar firmware | the radar's own version |

## Calibrating (once per room)
1. Press **Calibrate (empty room)**.
2. **Radar status** counts down 10 seconds. Walk out. (Pressing again cancels.)
3. It shows `Calibrating NN %`. Stay out until it says `Calibration done`.
4. If it says something moved, a person, fan or curtain was moving. Repeat.

The radar measures the echo of the empty room at each distance and sets its own thresholds a
little above it. The result is stored inside the radar and survives power cuts. Calibrate again
after moving the sensor or large furniture.

If the sensor misses a person sitting still, set **Calibration sensitivity** to High and
calibrate again. If it sees people who are not there, set it to Low and calibrate again.

## Troubleshooting
| Radar status says | Do this |
|---|---|
| No answer from the radar | Check 3.3 V and ground. T and R are the usual culprit: swap them. |
| Ready (simple reports only) | The radar would not switch to its full report form. Presence and distance still work; State shows Present instead of Moving / Still. |
| Calibration failed | The radar refused or stopped answering. Try again, then power-cycle it. |

While the radar is not answering, Presence reads "clear" and Radar problem turns on.

## How it is built
| File | What it is |
|---|---|
| `mellow-presence-c6.yaml` | the device: board, Wi-Fi and the radar package |
| `common/mellow-ld2402.yaml` | the radar package; can be pulled into any other ESPHome device |
| `common/mellow_ld2402_core.h` | the driver: plain C++, no ESP32 code in it |
| `common/mellow_ld2402.h` | connects the driver to the ESPHome serial port |
| `tools/ld2402_sim/` | the test bench |
| `enclosure/` | the printable case: STLs, STEP, the FreeCAD source and renders |

The driver never waits: every command to the radar is sent, and its answer awaited with a time
limit (0.6 s, three tries), while everything else keeps running. Settings from Home Assistant
are sent to the radar at every start, so a replaced radar picks them up.

The serial protocol is chapter 5 of Hi-Link's HLK-LD2402 user manual, available from the
[HLK-LD2402 product page](https://www.hlktech.com/en/Goods-248.html). Section numbers in the
driver refer to that manual.

## Testing
`tools/ld2402_sim` compiles the driver with the ESP32-C6 compiler (RISC-V, `-Os`) and runs it
instruction by instruction in a small simulator, against a model of the radar written from the
manual: 64 checks. Every command is compared byte for byte with the frames printed in the
manual, and the manual's sample report is read back. Then come the faults: lost answers, a radar
that is unplugged, plugged in late, restarted alone, too old to know "save", stuck at 50 %, and
the millisecond clock rolling over in the middle of a calibration.

```bash
esphome compile mellow-presence-c6.yaml   # once: this downloads the ESP32-C6 compiler
sh tools/ld2402_sim/build.sh              # on Windows: tools\ld2402_sim\build.bat
```

The simulator alone can't prove that a real LD2402 behaves as its manual says. That's what the test on a real radar is for, and it worked.

## Roadmap
- [x] First run on a real HLK-LD2402
- [x] Printable case
- [ ] Test print and fit check of the case
- [ ] Photos and a wiring picture

## Contributing
Issues and pull requests are welcome, especially results from real hardware. The issue form asks
for your board, the radar's firmware version and the log.

## License
[MIT](LICENSE) © 2026 CircuitBoss. Not affiliated with Hi-Link.
