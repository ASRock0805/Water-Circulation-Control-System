# Water-Circulation-Control-System

![Arduino C++](https://img.shields.io/badge/Arduino-C%2B%2B-0F4C81?style=flat-square&labelColor=24292F) ![Closed-Loop Control](https://img.shields.io/badge/Closed--Loop-Control-0F766E?style=flat-square&labelColor=24292F) ![License MIT](https://img.shields.io/badge/License-MIT-15803D?style=flat-square&labelColor=24292F)

## Overview

Consolidated archive of a ten-repository Arduino water-circulation
project family (2020–2021): pressure and flow sensing, pump actuation,
and closed-loop feedback control over I2C. All sketches are preserved
verbatim; consolidation added documentation only.

Conducted during graduate studies at the Department of Systems
Engineering and Naval Architecture, National Taiwan Ocean University
(NTOU) and research assistant tenure at the Material and Chemical
Research Laboratories (MCL), Industrial Technology Research Institute
(ITRI).


## Evolution Matrix

| Stage | Source repository | Path | Function |
|---|---|---|---|
| Sensing | Water-Pressure-Sensor | `01-sensing/Water_Pressure_Sensor/` | Analog pressure sampling |
| Sensing | Flow-Meter | `01-sensing/Flow_Meter/`, `Flow_Meter_without_INT/` | Pulse flow metering, interrupt and polling variants |
| Sensing | Integrated-Pressure-Flow-Sensor | `01-sensing/Integrated_Pressure_Flow_Sensor/` | Combined pressure and flow acquisition |
| Actuation | Pump-Control | `02-actuation/Pump_Control/`, `Pump_Controller/`, `Isolated_Pump_Control/` | Pump drive variants |
| Actuation | Water-Circulation-System | `02-actuation/Water_Circulation_System/` | Circulation sequencing |
| Closed loop | Isolated-Sensor-Pump-Control | `03-closed-loop-control/Isolated_Sensor_Pump_Control/` | Sensor-isolated pump control (I2C) |
| Closed loop | Feedback-Driven-Pump-Control | `03-closed-loop-control/Feedback_Driven_Pump_Control/` | Feedback-driven control |
| Closed loop | Sensor-Feedback-Pump-Control | `03-closed-loop-control/Sensor_Feedback_Pump_Control/` | Sensor feedback over I2C |
| Closed loop | Integrated-Sensor-Pump-Control | `03-closed-loop-control/Integrated_Sensor_Pump_Control/` | Integrated sensing and control |
| Closed loop | Water-Circulation-Control-System | `03-closed-loop-control/Water_Circulation_Control_System/` | Final integrated system |

## Hardware Summary (reverse-engineered from source)

| Signal | Definition in source | Notes |
|---|---|---|
| `flowPin` | D2 (variants: D3, A0) | Flow pulse input; interrupt-capable pin in most variants |
| `sigPin` | A0 (variant: A5) | Analog pressure signal |
| `pumpPin` | D5 (variant: D11) | Pump drive output |
| `MAIN_CTRL` | I2C address 1 | `Wire.begin(MAIN_CTRL)` |
| `PUMP_CTRL` | I2C address 2 | `Wire.begin(PUMP_CTRL)` |
| Sample count `N` | 800 | Averaging window in sensing sketches |
| Serial | 115200 baud (where specified) | Debug output |

Supply voltage, pull-up/pull-down resistors, sensor part numbers, and
physical wiring are `[Not specified in source; verify against physical hardware]`.

## Dependencies

Arduino core; `Wire.h` (I2C) in closed-loop sketches. No third-party
libraries are included by the archived sketches.

## Build

Open any sketch folder in the Arduino IDE (folder name matches the
`.ino` file) and compile for the target board used originally;
board selection is `[Not specified in source; verify against physical hardware]`.

## License

MIT License. Copyright (c) 2026 Yi-Xuan (Starke) Wang.
