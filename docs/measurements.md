# Phase 0 measurements

## FR7 OPTION port, camera unpowered (2026-12-13, DMM, resistance)

| Check | Reading | Meaning |
|---|---|---|
| a. pin 4 - pin 5 | 0 ohm | both ground, breakout numbering confirmed |
| b. pin 4 - camera chassis | 0 ohm | OPTION ground is tied to chassis (isolation stays required) |
| c. pin 4 - DC adapter plug sleeve | 0 ohm | to confirm how the plug was connected |
| d. pin 1 - pin 4 | 22 kohm | likely camera TX (hint only) |
| e. pin 2 - pin 4 | 4.25 kohm | in the RS-232 receiver range: likely camera RX (hint only) |

## FR7 OPTION port, camera powered (DC volts, black lead on pin 4)

| Pin | Setting = Off | Setting = On | Meaning |
|---|---|---|---|
| 5 | 0 V | not re-measured | ground |
| 1 | -5.52 V | -5.5 V | camera TX idling at RS-232 mark: direction confirmed |
| 2 | 0 V | 0 V | camera RX (input, not driven) |

Result: pin 1 = camera TX, pin 2 = camera RX, idle swing about -5.5 V (RS-232 levels). The pin direction and voltage gate is closed.

Still open: camera's actual baud and poll interval (needs an oscilloscope).

Decided 2026-12-24: VISCA TX moved from GPIO43 to GPIO3 to keep the ROM boot banner off the camera.
