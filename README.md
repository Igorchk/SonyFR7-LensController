# Sony FR7 DIY Zoom Controller

A DIY motorized zoom controller for the **Sony ILME-FR7** cinema PTZ camera. It is a home-built alternative to the Chrosziel CDM-SFR.

It plugs into the camera's **OPTION (RJ-45) port** and speaks Sony's *3rd-party lens controller* VISCA protocol. The camera then drives the zoom ring through a stepper motor, just as it would drive a native power-zoom lens. That covers:
- the Web App slider;
- the RM-IP500 joystick;
- the IR remote;
- PTZ presets and Zoom Sync.

> **Status (2026-12):** work in progress, **not yet connected to a camera.**
> - Done: the protocol firmware, motion stack and bench tools are built and host-tested, and the firmware boots on the target board.
> - Next: bench tests with the camera emulator once the RS-232 adapters arrive, then the first FR7 connection.
> - Some steps are gated on measurements that haven't been taken yet (see [Gates](#phase-0-gates)).

## How it works

```
FR7 OPTION port ──RS-232──► isolated transceiver ──► ESP32-S3 ──► TMC2209 ──► NEMA 17 ──► 0.8 MOD gear ──► zoom ring
 (pins 1,2,4,5 only)        (ADuM1201 + SP3232)      (VISCA,      (UART)       (dual       on the lens
                                                      motion)                  shaft) ◄── AS5600 encoder
```

- **Link:** 38400 8N1 VISCA. The firmware runs at +1 % (38784 baud), inside Sony's +0…+4 % window. The controller is device address 1.
- **Replies:** the controller answers every packet within **10 ms**, including while faulted. The target is <2 ms.
- **Isolation:** the camera link is galvanically isolated. The controller runs from its own 12 V adapter, so nothing touches the camera's power path.
- **Settings:** settings and calibrated zoom limits are saved in the ESP32-S3's onboard NVS flash. Saves are timed between camera requests.

## Hardware (v1)

| Part | Choice |
|---|---|
| MCU | LilyGO **T-Display-S3** (ESP32-S3R8, 16 MB flash), with the display and touch flex removed to free the pins |
| Motor driver | BTT **TMC2209 V1.3** StepStick (UART mode) |
| Motor | NEMA 17 **17HS8401B**, dual shaft (an encoder magnet goes on the rear shaft) |
| Encoder | **AS5600** module + diametric magnet |
| Camera interface | ADuM1201 isolator + SP3232 transceiver + TVS/series-R protection, Poyiccot RJ-45 screw-terminal breakout |
| Power | 12 V 2 A adapter, with reverse-polarity, PTC and TVS protection, plus a 5 V buck |

The controller parts cost about **$93**. The full list with sources is in [`hardware/BOM.md`](hardware/BOM.md) / [`BOM.csv`](hardware/BOM.csv), and the pin map is in [`firmware/include/hardware/pins.h`](firmware/include/hardware/pins.h).

## Repository layout

| Path | Contents |
|---|---|
| [`PLAN.md`](PLAN.md) | Full engineering plan: phases, decisions, wiring map, safety checklist, and the Developer Guide review (Appendix A) |
| [`firmware/`](firmware) | ESP-IDF firmware (PlatformIO). The protocol and motion logic are pure C in `components/` and are unit-tested on the host |
| [`tools/`](tools) | Python bench tools: FR7 camera emulator, passive RS-232 sniffer, reference controller simulator. See [`tools/README.md`](tools/README.md) |
| [`hardware/`](hardware) | Bill of materials |
| [`docs/`](docs) | Sony *Developer Guide for 3rd-Party Lens Controller* V1.00 ([public source](https://pro.sony/ue_US/product-resources/knowledge-panel/developer-guide-3rd-party-lens-controller)) |

### Firmware modules

| Module | Role |
|---|---|
| `components/visca_core` | VISCA framing, dispatch, 2-socket ACK/Completion handling, the §4.7 exclusivity matrix, status and inquiries |
| `components/motion_core` | Trapezoidal planner, speed curves, position mapping, hard-stop calibration, stall detection |
| `components/tmc2209` | TMC2209 register encoding and CRC |
| `components/nvs_store` | Versioned settings record. NVS writes are debounced and run on core 0 |
| `components/motion_sim` | Simulated lens, used until the motor hardware is wired |
| `src/` | Board glue: the VISCA UART, step generator (GPTimer ISR), TMC UART, AS5600 driver and the motion task |

## Building

You need [PlatformIO](https://platformio.org/). All commands run from `firmware/`.

Build firmware with the **simulated** motion backend:
```bash
pio run -e tdisplay_s3
```

Build and flash it:
```bash
pio run -e tdisplay_s3 -t upload
```

Build with the **real** TMC2209 + AS5600 backend. Its motion parameters are provisional:
```bash
pio run -e tdisplay_s3_motor
```

Run the host unit tests (no hardware needed):
```bash
pio test -e native
```

Open the debug console (USB-Serial/JTAG):
```bash
pio device monitor -e tdisplay_s3
```

If the port doesn't appear when flashing, hold **BOOT** and tap **RST**. On this board, resetting over USB can leave it in download mode; tap **RST** after flashing if it doesn't boot.

### Bench tools

```bash
python3 -m venv tools/.venv && tools/.venv/bin/pip install -r tools/requirements.txt
```

```bash
tools/.venv/bin/python -m pytest tools/tests -q
```

See [`tools/README.md`](tools/README.md) for running the emulator against the controller and for the safe pin-checking procedure on the FR7.

## Safety

The FR7 is expensive, and the OPTION port also carries tally and other lines. Read [`tools/README.md`](tools/README.md) and PLAN.md §1.4 before connecting anything:
- Wire **only pins 1, 2, 4 and 5**. Pins 3, 6, 7 and 8 get no copper.
- Never short 7/8 and never apply voltage to the port.
- The camera link stays galvanically isolated.
- Run the laptop on battery, or behind a USB isolator, whenever a powered camera is connected.
- Never plug or unplug the motor while the driver is powered.

## Phase 0 gates

Some steps wait on measurements of the camera and lens. The full table is in [`PLAN.md`](PLAN.md#phase-0-gates-measurements-deferred-2026-12-05). In short:
- **Before connecting anything to the FR7:** run the PLAN.md §1.4 checklist. Pin direction and swing are measured (`docs/measurements.md`), and VISCA TX is on GPIO3 to avoid the ROM boot banner.
- **Before buying the gear ring or designing the mount:** measure the ring OD, the rod geometry and the clearances.
- **Before driving a lens:** set the motor current, gear ratio and soft limits. They are `PROVISIONAL` in `motion_core.c`.
- **Before freezing the baud rate and timeouts:** measure the camera's real baud rate and poll interval.

## Roadmap

- [x] Plan, Developer Guide review, bench tools
- [x] BOM (v1)
- [x] VISCA firmware core + host tests
- [x] Motion stack (TMC2209, AS5600, homing)
- [ ] Bench test: emulator ↔ controller over RS-232, 24 h latency soak
- [ ] Phase 0 measurements on the FR7 and lens
- [ ] First FR7 connection and test matrix (Web App, RM-IP500, IR, presets ± Zoom Sync)
- [ ] Mechanics: 15 mm rod mount, swing arm, gear mesh
- [ ] v2 integrated PCB

## Disclaimer

This is an independent hobby project, not affiliated with or endorsed by Sony or Chrosziel. Connecting home-built hardware to your camera is at your own risk.
