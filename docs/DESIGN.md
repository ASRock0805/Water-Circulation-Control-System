# Design Document — Water-Circulation-Control-System

## 1. Purpose and Scope

This document describes the consolidated sensing, actuation, and
closed-loop control architecture reverse-engineered from the ten
archived Arduino sketches. Only behavior present in the source is
documented; unspecified electrical details are marked accordingly.

Conducted during graduate studies at the Department of Systems
Engineering and Naval Architecture, National Taiwan Ocean University
(NTOU) and research assistant tenure at the Material and Chemical
Research Laboratories (MCL), Industrial Technology Research Institute
(ITRI).


## 2. Hardware Topology

```mermaid
flowchart LR
  Pressure["Pressure sensor (analog sigPin A0/A5)"] --> MCU["Arduino MCU"]
  Flow["Flow meter (pulse flowPin D2/D3)"] --> MCU
  MCU -->|"I2C bus (Wire)"| Main["Main controller (addr 1)"]
  MCU -->|"I2C bus (Wire)"| PumpCtrl["Pump controller (addr 2)"]
  PumpCtrl --> Pump["Pump (pumpPin D5/D11)"]
  MCU --> Serial["Serial debug (115200 baud)"]
```

## 3. Closed-Loop Control State Machine

```mermaid
stateDiagram-v2
  [*] --> Initialize
  Initialize --> Sample: "setup complete"
  Sample --> Evaluate: "N=800 samples averaged"
  Evaluate --> DrivePump: "feedback below threshold"
  Evaluate --> Sample: "feedback within band"
  DrivePump --> Sample: "drive interval elapsed"
```

## 4. Sensing-to-Actuation Data Flow

```mermaid
sequenceDiagram
  participant S as "Sensors (pressure/flow)"
  participant M as "Main controller"
  participant P as "Pump controller (I2C addr 2)"
  S->>M: "Analog samples / pulse counts"
  M->>M: "Average over N=800, convert units"
  M->>P: "Wire transmission (control value)"
  P->>P: "Drive pumpPin output"
  M-->>S: "Next sampling cycle"
```

Averaged sensing value over the window defined in source (`N = 800`):

$$\bar{x} = \frac{1}{N}\sum_{i=1}^{N} x_i, \quad N = 800$$

## 5. Boundary Conditions and Known Limitations

- Pin assignments differ between variants (see README pinout table);
  each sketch must be matched to its original wiring.
- I2C addresses 1 and 2 are non-standard assignments defined in
  source; bus pull-ups are `[Not specified in source; verify against physical hardware]`.
- No watchdog, fault detection, or dry-run protection is present in
  the archived sketches.
