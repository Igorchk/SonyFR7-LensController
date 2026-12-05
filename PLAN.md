# Sony ILME-FR7 DIY Zoom Controller: Engineering Plan

Status: Phase 0 in progress (bench tools built in `tools/`). No firmware or schematics yet.
Source of truth: the `sony-fr7-lens-controller` skill (`SKILL.md`, `visca-protocol-spec.md`, `hardware-and-wiring.md`, `sources-and-repos.md`).
Labels: **[C]** confirmed by a Sony, Chrosziel or ADI document · **[I]** inferred or design judgement · **[U]** unverified part data or bench fact, to check before relying on it.

## Goals and non-negotiables
- One zoom axis on the FR7 OPTION port. It must work with the Web App, the RM-IP500, the IR remote, PTZ presets and Zoom Sync. Focus stays with the lens's AF.
- The priorities, in this order: **zero electrical risk to the FR7**, then reliability, ease of assembly and debugging, and cost.
- Protocol invariants from the skill:
  - The controller is a passive slave at address 1.
  - It never self-initializes.
  - Initialization ends at Wide (0000h).
  - It replies to everything within 10 ms, forever, even when faulted.
  - Baud is 38400 8N1 with a +0 to +4% tolerance (never slow).

## Build path decision

| | **Path 1: Modular v1 (recommended)** | Path 2: Integrated v2 PCB |
|---|---|---|
| What | ESP32-S3 DevKit, TMC2209 StepStick, AS5600 breakout, Pololu buck (settings in onboard NVS), plus one small hand-built **isolated camera-interface board** | Custom KiCad board: protection, buck, TMC2209, isolated RS-232 and MCU on one PCB |
| Cost (qty 1) | about $110–150 in parts | about $60–90 BOM, plus $30–60 for PCB and assembly, plus 2–4 weeks per spin |
| Debuggability | Every block can be probed and swapped. The built-in USB-Serial/JTAG gives logs and GDB on the same cable | Needs test points; a layout bug costs a re-spin |
| Risk | Wiring errors on protoboard, mitigated by a pre-connection checklist | Unknowns (TX/RX direction, swing, timing) get frozen into copper too early |
| When | **Now**: closes every [U] in the skill | After v1 passes the full FR7 test matrix (Phase 4) |

**Recommendation:** start with Path 1. Treat PD-Stepper (ESP32-S3 + TMC2209 + AS5600 + USB-C PD, GPL-3.0) as a reference design, and as an optional "v1b" if a board can be bought and exposes 2 free GPIOs for the VISCA UART. Firmware uses a `board_pins.h` per board, so moving to v1b or v2 is a pin-map change.

**MCU: ESP32-S3** (ESP32-S3-DevKitC-1-N8R8) rather than RP2040/RP2350. Reasons:
- Dual core: the VISCA task is pinned alone to core 1.
- Hardware RMT/MCPWM generates step pulses.
- Native USB-Serial/JTAG means one cable for logs and debugging.
- Optional Wi-Fi is available later for a teach/jog page.
- PD-Stepper is proven on the same chip.

Persistence moved from FRAM to the onboard ESP32-S3 NVS flash on 2026-12-05 (see Decision 3). Internal-flash writes pause the cache on both cores, so `nvs_store` writes rarely, debounces them, and times each write to just after a VISCA reply. Late replies are counted, and FRAM is the fallback. RP2040/RP2350 stays the fallback if ESP32-S3 timing ever fails (copy-to-RAM build plus PIO stepping).

## Repository layout (target)
```
SonyFR7-LensController/
  PLAN.md
  docs/        Developer Guide PDF, measurements.md, bench-log.md, captures/ (sniffer logs)
  tools/       Python: VISCA codec, test vectors, camera emulator, lens simulator, sniffer
  firmware/    ESP-IDF project, host unit tests, host simulator
  hardware/    v1 wiring tables, BOM.csv, photos; later kicad/ for v2
  mechanical/  OpenSCAD (+ BOSL2) sources, STL exports
```
Run `git init` before Phase 0 work begins, so captures and measurements are versioned.

---

## Phase 0: Spec closure and bench discovery (no custom hardware)

### 0.1 Developer Guide visual review (§4.7 and §7)
**Done 2026-12-04.** The PDF is in `docs/`. Findings and the resulting spec diff are in **Appendix A**. The table below records what was extracted:

| DG section | Extract | Updates in `visca-protocol-spec.md` |
|---|---|---|
| §4.7 exclusivity matrix | Every cell: new command × running command (INITIALIZE, DIRECT, DIRECT-HRS, DIRECT-MOVE-TIME, speed zoom, HRS zoom, stop, settings) → execute, overtake, `41` or stop-first | Replace the partial table in §4 and remove every [I] it settles. Update SKILL.md rule 7 |
| §7 Case 1: camera running, controller powered later | Order of Network Change, Address Set, IF_Clear (broadcast vs addressed), VersionInq, settings push, first poll | Rewrite the §10 session. Resolve "[I] which IF_Clear form" and "[I] VersionInq sent?" |
| §7 Case 2: controller first, camera boots later | Whether the camera retries Address Set, and its timing | §10 "controller powered first" |
| §7 Case 3: Standby On→Off | Whether IF_Clear or re-init is expected, and whether q must persist | §10 standby case |
| §7 Preset Recall, PTZ sync OFF / ON | Which DIRECT variant is used, speed or time encoding, any Zoom Stop before it | §10 preset sections. Resolve SKILL §6 open items |
| §7 Cancel of absolute position | Whether Cancel is followed by a Completion or a status poll | §8 socket rules 6–7 |
| Any timing annotations | Poll interval, timeout, retry count, DIRECT-MOVE-TIME max | §7 timing rules |

Housekeeping (done 2026-12-04): the skill's reference files now live in `references/`, matching SKILL.md's links and the `.skill` package layout.

### 0.2 Safe measurement checklist (before anything of ours touches the camera)
Tools: DMM (10 MΩ), oscilloscope with a 10× probe, an RJ-45 breakout with screw terminals and a short patch cable, calipers, a 0–5 kg spring or luggage scale, and string.

**Electrical (OPTION port)**
1. **Map the breakout first, with the camera disconnected.** Do a continuity test from plug pin 1–8 to the terminals. Confirm the numbering convention: latch down, contacts facing you, pin 1 on the left; in T568B pin 1 is white/orange. Compare against the Help Guide figure.
2. Camera on its own brick, nothing else connected. Set Technical > Lens Controller > Setting = **On** (the unit reboots).
3. Plug in the breakout. **DMM in DC volts only, black lead on pin 4.** Never use the resistance or continuity range on a powered port. Measure pins 1, 2 and 5:
   - The camera TX should idle at **−5 to −12 V** (mark).
   - The camera RX input should sit near 0 V.
   - Pin 5 should read 0 V.
   - Repeat with Setting = Off.
   - Record the results in `docs/measurements.md`.
4. Pins 3, 6, 7 and 8: DMM voltage only, optional. **Never short 7/8 to GND, and never apply voltage.**
5. **Scope, probe ground to pin 4 only.** Run the laptop/scope on battery or use an isolated scope if possible. On the TX pin, capture:
   - the high and low levels;
   - the bit time (expect 26.04 µs), and from it the camera's **actual** baud;
   - the decoded bytes (expect `88 30 01 FF` / `81 09 7E 04 4A FF` bursts with Setting On);
   - the burst-to-burst interval, which gives a first estimate of the poll interval.
6. Camera **off and unplugged**: measure continuity from pin 4 to the camera chassis and to the DC brick's negative. This shows how the OPTION GND relates to earth and informs the isolation decision.
7. Brick: read the label (V, A, W) and measure the DC plug OD/ID. This is only needed if a Y-tap is ever chosen.

**Mechanical** (Phase 3 depends on these; record them in `docs/measurements.md`)

| # | Measurement | Expected / note |
|---|---|---|
| M1 | Rod diameter | 15.0 mm [C] |
| M2 | Rod centre-to-centre spacing | LWS 60 mm? [U] |
| M3 | Rod centreline height below the lens optical axis | LWS 41.5 mm? [U] |
| M4 | Usable rod length forward of the lens-support clamp | |
| M5 | Axial distance from the rod reference face (support front) to the zoom-ring centre plane | |
| M6 | Zoom ring OD and grip width; whether it is already geared | |
| M7 | Zoom throw angle: tape-mark the ring, measure arc length L, θ = 360·L/(π·OD) | 60–120° typical |
| M8 | Ring torque: wrap string around the ring, pull with the scale, T = F·OD/2. Take breakaway and running values in both directions, room temperature and cold if possible | Sizes motor current |
| M9 | Free envelope around the lens (below, left, right) across the full pan/tilt range; where the tilt axis is | Motor placement |
| M10 | Lens model, and whether it has hard zoom stops; confirm the zoom is mechanical, not power-zoom | Calibration mode |
| M11 | OPTION port position relative to the pan axis | Cable routing |

### 0.3 Python desktop tooling (`tools/`): **built 2026-12-04**
Python 3.11+ with `pyserial` and `pytest`, in `tools/.venv`. Usage, wiring and the safe probing steps are in `tools/README.md`. `python -m pytest tools/tests` runs 42 tests, including the full emulator run against the simulator over a pty, so no `socat` is needed.

**`tools/visca/`: shared codec and single source of truth**
- `codec.py`: framing, packet builders and decoders for every packet in the spec, plus pretty names. **Built.**
- `vectors.yaml` + `gen_c_vectors.py` (shared request → reply vectors for the C host tests): **deferred to Phase 2**, where the C tests that consume them are written.

**`tools/fr7_emulator.py`: FR7 camera emulator** (built)
- Plays the camera at 38400 8N1. Main options: `--port`, `--scenario`, `--poll-ms` (default 100), `--deadline-ms` (10), `--adapter-overhead-ms`, `--calibrate-loopback`, `--log`.
- Scenarios follow DG §7: `startup`, `interface`, `init`, `standby`, `speed`, `direct`, `preset_off` (DIRECT-HRS/DIRECT), `preset_on` (MOVE TIME, arrival time checked), `cancel`, `overtake`, `exclusivity` (§4.7 spot checks), `settings`, `errors` (>16 B, nibble >0x0F, position >4000h, speed 7FFFh, p=8, unknown opcode, foreign header), `poll` (soak), `full`.
- It checks every reply against the skill, and checks every reply and instant Completion against the 10 ms deadline. Host latency is coarse because USB-serial adds 1–16 ms; precise latency comes from the firmware's own stats and GPIO (Phase 2).
- Output: a pass/fail summary, and optionally a JSONL trace that `fr7_passive_sniffer.py --replay` can read.

**`tools/lens_sim.py`: reference controller** (built)
- Python implementation of the controller state machine from the spec, including the §4.7 matrix. It is an executable spec.
- `--pty` serves a pseudo-terminal for desktop runs. Fault injection: `--reply-delay-ms`, `--fail-init`, `--no-network-change`.
- Later it is cross-checked against the C core (differential test).

**`tools/fr7_passive_sniffer.py`: passive sniffer** (built)
- Hardware: two **true RS-232 USB adapters, receive-only** (Decision 6).
  - A 1:1 RJ-45 pass-through goes between the FR7 and the controller.
  - Adapter "cam" RXD taps the camera TX pin; adapter "ctl" RXD taps pin 2; both GNDs go to pin 4.
  - Neither adapter's TXD is connected.
  - Alternative: a MAX3232 tap board feeding two 3.3 V USB-UART adapters.
- Each tap adds a ~5 kΩ load in parallel, so confirm on the scope that the swing stays at ±5 V or more.
- Run the laptop on battery, or through a USB isolator, whenever the tap is on a powered camera.
- Software:
  - Opens both ports and timestamps every byte.
  - Frames on FF and decodes through `codec.py`.
  - Prints an annotated timeline: direction, name, socket, gap, and request→reply latency.
  - Writes JSONL and has a `--replay` mode.
  - `--stats` gives a poll-interval histogram and the set of unique commands; `--mermaid` emits sequence diagrams for the spec update.
  - `--saleae-csv` imports logic-analyzer exports for µs timing.
- Uses: (a) the emulator against firmware on the bench, (b) **optionally a rented CDM-SFR on the FR7** (Decision 5), and (c) our controller on the FR7.

**Phase 0 exit criteria**
- The pin direction, swing and camera baud are measured and recorded.
- The DG §4.7/§7 diff is applied to `visca-protocol-spec.md`, or the PDF is confirmed unavailable.
- M1–M11 are recorded.
- The emulator passes every scenario against `lens_sim.py` over `socat`.

---

## Phase 1: Hardware BOM and wiring architecture

### 1.1 Power and isolation recommendation
| Option | Verdict |
|---|---|
| **Standalone 12 V brick + galvanically isolated RS-232 (recommended)** | The only galvanic contact with the FR7 is the isolated RS-232 side. Nothing touches the camera's power path. It works on brick and PoE++ installs alike. During bring-up the laptop's USB ground never meets the camera. 12 V hot-plug ringing (≤2× = 24 V) stays under the TMC2209's 29 V maximum. A 12 V motor is plenty for 30–60 rpm |
| FR7 19.5 V Y-tap (Chrosziel style) | One cable, but it inserts our connectors and fuse into the camera's supply path. The brick wattage is unknown [U], ringing can reach ~39 V against a 29 V driver, and it is useless on PoE++. Revisit for v2 only if single-cable rigging matters |

Isolation is used **in v1 regardless of the power source**. A laptop is always on USB during bring-up, so a non-isolated link would ground-loop the camera through the laptop.

### 1.2 v1 BOM: **verified 2026-12-05, see [`hardware/BOM.csv`](hardware/BOM.csv) and [`hardware/BOM.md`](hardware/BOM.md)**

| Group | ~USD | When |
|---|---|---|
| Controller electronics (C1–C25) | 100 | Order now (C1 MCU already owned: T-Display-S3) |
| Bench: US232R-10 emulator adapter + DB9 breakout (T1–T2) | 28 | Order now |
| Sniffer adapters, pass-through, camera cable, USB isolator (L1–L4) | 110 | When the camera is available |
| Gear ring, pinion, rod clamp (G1–G3) | 40 | **Gated** on Phase 0 measurements |

Changes found during verification:
- The TI MAX3232IN (DIP) is replaced by the **SparkFun BOB-11189** breakout (SP3232EB, 3.3 V, caps on board).
- The MCP1700 is replaced by the **MCP1702-3302E/TO** (13.2 V max in), plus a 1 kΩ dummy load on the B0505S output.
- The **ADM3251E is dropped**: it needs 5 V and its logic is not ESP32-safe.
- The isolation barrier is rated **~1.5 kVDC**, set by the B0505S [U].
- The encoder is a generic **AS5600 I2C module** plus a diametric magnet. Final v1 choices (2026-12-05): Poyiccot RJ-45 breakout (C10), BTT TMC2209 V1.3 (C11), dual-shaft 17HS8401B (C12), AS5600 module + magnet (C13/C14).
- **C15 FRAM removed:** settings live in the ESP32-S3's onboard NVS.

Bench tools you already need: a DMM, scope, calipers and a spring scale. A logic analyzer is optional and goes **only on the 3.3 V side**.

### 1.3 Wiring map (assumes pin 1 = camera TX; the swap jumper covers the opposite)

**J1 RJ-45 → isolated domain (GND_ISO)**

| J1 pin | Net | Connection |
|---|---|---|
| 1 | CAM_TX | 47 Ω → node A; TVS A–GND_ISO; node A → **JP1** → transceiver **R1IN** (RS-232 side of BOB-11189) |
| 2 | CAM_RX | transceiver **T1OUT** → **JP1** → node B; TVS B–GND_ISO; node B → 47 Ω → J1.2 |
| 4, 5 | GND_ISO | Iso ground (B0505S out−, LDO GND, BOB-11189 GND, ADuM GND2) |
| 3, 6, 7, 8 | — | **No copper.** Cut the pads or leave them unsoldered |
| Shield | — | 1 nF / 1 MΩ to GND_ISO (optional) |

JP1 is a 2×2 header block that selects A↔R1IN / B↔T1OUT (default) or the crossed pairing.

**SparkFun BOB-11189 transceiver (iso side, VCC = 3V3_ISO):** its charge-pump capacitors are on the board.
- R1OUT → ADuM channel "iso→MCU"; ADuM channel "MCU→iso" → T1IN.
- T2IN → GND_ISO; R2IN open.
- Take R1IN/T1OUT from the board's RS-232-side pads, checked against SparkFun's schematic before soldering.
- DIP alternative (MAX3232ECPE+): R1IN 13, T1OUT 14, R1OUT 12, T1IN 11, VCC 16, GND 15, with 100 nF on C1±/C2±/V+/V−.

**ADuM1201 (power and ground per the datasheet):** side 1 is 3V3 / GND_LOGIC (MCU), side 2 is 3V3_ISO / GND_ISO. **Keep ≥2 mm creepage: cut protoboard strips under the adapter and the B0505S. GND_ISO never connects to GND_LOGIC.**

**Isolated power:** 5V_LOGIC → B0505S in; B0505S out (1 kΩ dummy load) → MCP1702-3302E → 3V3_ISO.

**v1 board: LilyGO T-Display-S3, already owned** (bench check 2026-12-05 with esptool):
- ESP32-S3 (QFN56) rev v0.2, 8 MB PSRAM, 16 MB flash, native USB-Serial/JTAG. The same chip family as the DevKit, so no firmware change beyond `board_pins.h` (`tdisplay_s3`).
- With the screen removed, 13 header GPIOs are free, plus the onboard KEY button (GPIO14).
- Pins 35–37 (octal PSRAM) and 39–48 (LCD bus, not on the header) stay unused.

**GPIO map, `board_pins.h` = `tdisplay_s3`** [U: check against LilyGO's pin diagram before soldering]:

| Function | GPIO | Peer |
|---|---|---|
| VISCA UART TX / RX | 43 / 44 | ADuM side-1 "MCU→iso" input / "iso→MCU" output |
| TMC UART TX / RX | 17 / 18 | 1 kΩ → PDN_UART / PDN_UART direct |
| STEP / DIR / EN | 1 / 2 / 10 | TMC; 10 kΩ pull-up on EN so the driver is disabled at boot |
| TMC DIAG | 11 | StallGuard (secondary stall input) |
| I2C SDA / SCL | 12 / 13 | AS5600 (0x36) only, 4.7 kΩ pull-ups (FRAM removed) |
| JOG+ / JOG− buttons | 16 / 21 | To GND, internal pull-ups |
| INIT button | 14 | Onboard KEY button |
| Status LED + latency probe | 3 | LED + 1 kΩ to GND. In latency-test builds it pulses instead (GPIO3 is a strapping pin, so an LED to GND is harmless at boot) |
| Power | 5V pin | From the D24V10F5 through the 1N5817 back-feed diode |

The DevKit map below is kept for reference, or if the T-Display-S3 runs out of pins.

**ESP32-S3 GPIO map (`board_pins.h`, devkit_v1).** This avoids the strapping pins 0/3/45/46, USB 19/20, flash/PSRAM 26–37 and the LED pin.

| Function | GPIO | Peer |
|---|---|---|
| VISCA UART1 TX | 17 | ADuM side-1 "MCU→iso" input |
| VISCA UART1 RX | 18 | ADuM side-1 "iso→MCU" output |
| TMC UART2 TX | 15 | 1 kΩ → TMC PDN_UART |
| TMC UART2 RX | 16 | TMC PDN_UART (direct) |
| STEP / DIR / EN | 4 / 5 / 6 | TMC STEP / DIR / EN (EN high = disabled at boot) |
| TMC DIAG | 7 | StallGuard output (secondary stall input) |
| I2C0 SDA/SCL (encoder) | 8 / 9 | AS5600 (4.7 kΩ pull-ups if the module lacks them; DIR pin to GND) |
| I2C1 SDA/SCL | 10 / 11 | (was FRAM; unused since 2026-12-05) |
| INIT / JOG+ / JOG− buttons | 12 / 13 / 14 | To GND, internal pull-ups |
| Latency probe | 21 | Pulses at RX `FF` and at the first TX byte (logic analyzer / scope) |
| Status LED | onboard RGB (48 or 38) | Optional panel LED on 47 |
| Logs, console, JTAG | USB (19/20) | Laptop |

**TMC2209 module:**
- VM → 12 V rail, with its own 100 µF electrolytic at the pins.
- GND → star point.
- VIO → 3V3_LOGIC.
- MS1 = MS2 = GND (UART address 0).
- Motor coils A1/A2 and B1/B2 → JST-XH, using the pairs the motor datasheet gives.

**Power tree:**
- DC jack → 1N5822 → MF-R110 → P6KE18A to GND → 220 µF.
- The **star GND point** sits at the bulk cap.
- Branches: VM (TMC2209) and the D24V10F5 → 5V_LOGIC (DevKit 5 V pin and B0505S in).
- The motor current returns straight to the star.
- **Do not back-feed:** while USB is plugged in, check the DevKit schematic for diode-OR on 5 V, or add a Schottky in the 5 V feed [U].

**Emulator adapter cable (bench):** US232R DB9 pin 3 (TXD) → J1.1; DB9 pin 2 (RXD) ← J1.2; DB9 pin 5 → J1.4.

### 1.4 Safety checklist: run in order before the first FR7 connection
1. Visual check: J1 pins 3/6/7/8 have no copper. Measure ≥10 MΩ between GND_ISO and GND_LOGIC (power off).
2. Power-up with no motor connected and no camera: measure 12 V, 5 V, 3V3 and 3V3_ISO (3.2–3.4 V).
3. **Hot-plug test:** scope on VM, plug the 12 V jack 10×, record the peak. Target ≤20 V; 29 V is the TMC2209 abs max.
4. **Never connect or disconnect the motor while the driver is powered.** This kills StepStick drivers. EN stays high (disabled) until the firmware finishes configuring the TMC.
5. Run the emulator through the adapter cable: confirm the controller TX swings beyond ±5 V on J1.2, the full scenario suite passes, and the latency stats are <2 ms.
6. PoE and Ethernet safety:
   - With 3/6/7/8 open, a standards PSE sees no 25 kΩ signature, so it never powers the line.
   - Passive injectors (4/5 + / 7/8 −, or 1/2 vs 3/6) find no return path. Common-mode voltage is held by the isolation barrier (~1.5 kVDC, B0505S-limited).
   - Ethernet signalling into the TVS and receiver is harmless.
   - A wrong plug into the FR7 LAN port (a PD that sources no power) only loads our TX, which is short-circuit-limited.
   - The firmware shows a "no camera" LED pattern if no VISCA traffic arrives for 5 s. That makes a misconnection visible.
7. Cable labelled and colour-coded. First FR7 connection: **both units off**, connect, power the camera, then the controller.
8. Wear an ESD strap while handling the open boards. The enclosure keeps the iso side covered.

**Phase 1 exit criteria:** the BOM is verified and ordered, the v1 is assembled, and steps 1–5 of the checklist pass on the bench.

---

## Phase 2: Firmware architecture and verification plan

### 2.1 Framework
**PlatformIO with `framework = espidf`** (platform `espressif32@6.5.0`, ESP-IDF 5.1.2, board `lilygo-t-display-s3`), chosen 2026-12-05. There are two environments:
- `tdisplay_s3`: the firmware.
- `native`: host Unity tests.

ESP-IDF rather than Arduino keeps explicit control of IRAM ISRs, FreeRTOS core pinning, task priorities and `sdkconfig`.

**As built** (`firmware/`): the protocol core lives in `components/` (`visca_core`, `nvs_store`, `motion_sim`, `motion_core`, `tmc2209`), which build both as ESP-IDF components and as PlatformIO native libraries. Pins are in `include/hardware/pins.h`, and the board glue is in `src/`. Until the TMC2209 task exists, `motion_sim` stands in for the motor, so the real board can already answer `tools/fr7_emulator.py`.
- Debugging uses the S3's built-in USB-Serial/JTAG (OpenOCD/GDB) over the same cable as the logs.
- All protocol, motion and calibration logic is **pure C with no IDF includes**, so it builds and runs on the Mac.

### 2.2 Directory and module structure
```
firmware/
  CMakeLists.txt  sdkconfig.defaults  partitions.csv
  main/app_main.c            init order, task creation, Network Change after power-on
  main/board_pins.h          devkit_v1 | pd_stepper | v2_pcb
  components/
    visca_core/   (pure C)   visca_frame.c      framer: FF-terminated, >16 B → 90 60 01 FF, resync
                             visca_dispatch.c   table-driven parse → action + reply builder
                             sockets.c          2 sockets, ACK/Completion/41/03/04/05 rules, overtake
                             status_model.c     {p,q,s,u,errcode,pos} snapshot → 90 50 pq rs tu FF
                             settings.c         Mode/Reverse/LED/Adjustment validation
                             error_codes.h      maker error codes (table below)
    motion_core/  (pure C)   planner.c (trapezoid; MOVE-TIME solve), speed_curves.c (p0–7, HRS → v per Mode),
                             pos_map.c (µsteps ↔ 0000–4000h, REVERSE, soft limits, deadband)
    calib_core/   (pure C)   calibration state machine over hal_motor/hal_encoder interfaces
    nvs_core/     (pure C)   versioned record, CRC32, A/B slots, defaults, migration
    uart_visca/   (IDF)      UART1 config + baud self-check, RX task, single-writer TX, latency GPIO + stats
    motion/       (IDF)      tmc2209.c (UART regs, CRC8, GSTAT/DRV_STATUS), step generation (RMT), motion task
    encoder/      (IDF)      AS5600 driver, multi-turn unwrap, magnet status (MD/ML/MH)
    calib/        (IDF)      binds calib_core to motion/encoder; runs in the motion task
    nvs_store/    (IDF)      ESP32 NVS blob, core-0 task: 500 ms debounce + safe-window timing
    status_led/   (IDF)      led_strip/RMT: q0 slow, q2 fast, q3 solid, fault pattern, no-camera pattern; INDICATION Off = may show boot/init, dark once INITIALIZE completes (DG §4.6.12)
    diag/         (IDF)      USB console: stats, trace on/off, status, jog, teach limits, nvs dump
  test_host/                 CMake + Unity; links the *_core components; vectors.h from tools/visca/vectors.yaml
  host_sim/                  fr7_lens_host: cores + simulated motor/encoder, serves a pty → fr7_emulator.py
```
The requested module names map 1:1: `uart_visca`, `visca_dispatch` and `sockets` (inside visca_core), `motion`, `encoder`, `calib`, `nvs`, `status_led`.

**Tasks:**
- Core 1: `visca` (highest app priority), then `motion` (1 kHz loop; step pulses come from RMT hardware, not the CPU).
- Core 0: `encoder` (1 kHz I2C reads), `nvs` (low priority), `led`, `diag`. Wi-Fi stays **off** in v1.
- The status struct is shared under a `portMUX` spinlock. The dispatcher only reads the snapshot; it never touches hardware.
- The motion and calib code post `{socket, COMPLETION}` events to the visca task's queue. **The visca task is the only UART writer**, which guarantees packets never interleave.

**Step generation:** use the FastAccelStepper ESP-IDF component (MIT, RMT backend on S3) [U: check S3/IDF5 support], with an own MCPWM/GPTimer generator as the fallback. A 1-day spike decides this first.

**Phase 2b, as built (2026-12-05):**
- Components:
  - `tmc2209`: datagrams, CRC8, current scaling, register values.
  - `motion_core`: speed curves for modes 0/1, the position map, a trapezoidal planner with soft limits, the MOVE-TIME speed solve, encoder divergence, hard-stop homing (`calib`) and `motion_ctrl`.
- Target glue in `src/`:
  - `stepgen` (GPTimer at 10 MHz, IRAM ISR that counts steps);
  - `tmc_uart` (single-wire with echo, writes verified with IFCNT);
  - `as5600` (status + raw angle, multi-turn unwrap);
  - `motion_hw` (1 kHz task on core 0, queues to the VISCA task).
- Builds:
  - `pio run -e tdisplay_s3` keeps simulated motion.
  - `pio run -e tdisplay_s3_motor` uses the real driver.
- The motion parameters are **PROVISIONAL** until the Phase 0 gate is cleared.
- Not yet bench-tested: the parts haven't arrived.

### 2.3 Guarantees and how each is verified

| Requirement | Design | Verification |
|---|---|---|
| **Baud 38400, +0 to +4%** | The S3 UART fractional divider (APB 80 MHz) gives an error under 0.01%. Target **+1.0% (38784)** to centre within the window and stay ~1% from the camera's measured baud (final choice after Phase 0 step 5). At boot, `uart_get_baudrate()` is asserted to be within [38400, 39936]; otherwise the firmware refuses to start the link and reports a system error | Host unit test of the divider math; scope bit time 25.8 µs (±0.5%); emulator run at the camera's measured rate |
| **Reply <10 ms (target <2 ms)** | RX full-threshold 1 byte, ISR in IRAM (`CONFIG_UART_ISR_IN_IRAM`), visca task woken per byte, dispatch <50 µs, reply copied into the TX ring without blocking. No flash, I2C, Wi-Fi or logging in the reply path (traces go via a lock-free ring to `diag` on core 0) | Firmware timestamps RX `FF` → TX-FIFO write and keeps max/avg/histogram (`stats` command); GPIO 21 pulse pair on a logic analyzer; acceptance is **max <2 ms over a 24 h soak** at a 20 ms poll with random motion |
| **NVS without missing the deadline** | Onboard NVS (one versioned blob, NVS wear-levels across pages and checks a CRC per entry). The core-0 task writes only on change, debounced 500 ms, and only in a *safe window*: right after a reply was queued with nothing pending, or when the link has been idle for over 200 ms (5 s cap). Flash ops pause both cores (no auto-suspend on S3/Winbond in IDF 5.1); the UART RX ISR is in IRAM, so bytes are buffered, not lost | Host tests of the record codec; on target the `diag` stats count replies over 2 ms and 10 ms, and log the reply latency right after each write |
| **Safe calibration** | On INITIALIZE only: (1) stop, q=2, s=1; (2) IRUN 30–50%, slow (~10–20 motor rpm) toward Wide (direction per REVERSE); (3) stall = encoder lags the commanded position by >2 full steps for 50 ms (primary), DIAG/StallGuard (secondary, above TCOOLTHRS only), max travel (configurable, default 3 motor revs) or a 20 s per-leg timeout; (4) back off, then Tele the same way; (5) check span ≥ minimum (e.g. 30° of ring); (6) soft limits 1–2° of ring inside each stop, using the configured gear ratio; (7) save to NVS, drive to Wide, pos = 0000h; (8) restore IRUN, q=3, s=0, Completion | Host `calib_core` tests with a simulated motor: normal, no Wide stop, no Tele stop, span too small, encoder missing, IF_Clear/Cancel mid-init (→ q=1, pos 0000h). On the bench: a ring held by hand at low IRUN, magnet removed |
| **Run-time safety** | All targets clamped to soft limits. A continuous encoder-vs-command divergence check → stop, EN off, p=1, u=2, error code, **no auto-retry**. TMC GSTAT/DRV_STATUS polled (overtemperature, short to GND → u=1). Task watchdog on visca and motion; on a motion WDT, EN goes high. Brown-out detector on | Fault-injection scenarios in the emulator (`--inject`); confirm the controller keeps answering every packet while faulted and still accepts INITIALIZE |

**Maker error codes** (ERROR CODE inquiry):

| Code | Meaning |
|---|---|
| 0x0000 | Normal |
| 0x0101 | Wide stop not found |
| 0x0102 | Tele stop not found |
| 0x0103 | Span too small |
| 0x0104 | Init timeout |
| 0x0105 | Init aborted |
| 0x0201 | Encoder missing / magnet fault |
| 0x0202 | Encoder–step divergence (rotation error) |
| 0x0203 | Move timeout |
| 0x0301 | Driver fault (overtemperature / short) |
| 0x0302 | Driver UART no response |
| 0x0401 | Baud self-check failed |

**Behaviours needing a bench decision, each behind a config flag:**
- ~~An overtaken DIRECT closes with Completion or `04`~~: **settled by DG §7.5.2.1: Completion on the old socket** (Appendix A).
- ZOOM STOP while a DIRECT* is running: stop and complete both sockets (default, VISCA convention) or `41`. It is absent from the §4.7 matrix.
- HRS speed 0000h is treated as the slowest crawl (default) or as stop.
- A REVERSE *change* invalidates calibration → q=0 (an unchanged REVERSE push at boot is a no-op).
- Modes supported: 0 (linear) and 1 (exponential, finer at low speed); 2–15 return `90 60 02 FF`.
- VersionInq returns vendor 0000h, model 0001h, ROM = firmware version, sockets 02 (Decision 8).

### 2.4 Host-side unit tests (`firmware/test_host`, run with `ctest`; Python side with `pytest`)
Every row is driven from `vectors.yaml` where it is a request/reply pair.
1. **Framing:**
   - valid frames, including back-to-back and split across reads;
   - >16 bytes → `90 60 01 FF` then resync;
   - garbage without FF;
   - a first byte that is not `8x` is discarded;
   - a foreign header (`82`, `83`) is ignored silently.
2. **Interface:**
   - Address Set → `88 30 02 FF` in every state;
   - IF_Clear addressed → `90 50 FF`, which stops DIRECT*/INIT and frees sockets;
   - IF_Clear broadcast → echo;
   - Cancel on a busy socket 1/2 → `90 6z 04 FF`, no Completion;
   - Cancel on an idle or invalid socket → `90 6z 05 FF`;
   - VersionInq format;
   - Network Change sent once at boot.
3. **Every command:**
   - INITIALIZE, Zoom Stop, Standard Tele/Wide, Variable 2p/3p for p 0–7 (p 8–F → `02`);
   - HRS Tele/Wide/Stop, with speed 7FFFh or a nibble >0F → `02`;
   - DIRECT at 0000h/4000h, and 4001h → `02`;
   - DIRECT-HRS and DIRECT-MOVE-TIME, including boundary times;
   - each setting with legal, illegal and unsupported values → `02`;
   - wrong parameter count → `02`.
4. **Every inquiry:** ZOOM POSITION, STATUS, ERROR CODE, Mode, Reverse, LED and Adjustment. Never ACK, always socket 0, valid in every state.
5. **State and exclusivity** (all 49 cells of the DG §4.7 matrix in Appendix A, plus):
   - motion before init → `41`;
   - any speed zoom (standard/variable/HRS) during DIRECT* → `41`;
   - DIRECT/DIRECT-HRS during DIRECT/DIRECT-HRS or speed zoom → overtake (new socket ACK, old socket Completion);
   - DIRECT-MOVE-TIME during any DIRECT* → `41`; DIRECT* during DIRECT-MOVE-TIME → `41`;
   - any motion during INIT → `41`; INIT during any motion → `41`;
   - INIT during INIT → `41`;
   - INIT accepted during a fault;
   - a third command with both sockets busy → `90 60 03 FF`;
   - instant commands → ACK+Completion back-to-back.
6. **Status encoding:** every row of the spec's example table (boot, initializing, ready idle/moving, failed, rotation error, system error).
7. **motion_core:**
   - p/HRS → velocity monotonic per mode;
   - the MOVE-TIME solve arrives within ±1 tick including acceleration, and clamps to vmax;
   - REVERSE mapping; soft-limit clamping;
   - deadband: the position is constant while stopped.
8. **calib_core:** the scenarios listed in 2.3.
9. **nvs_core:** defaults, round-trip, CRC fail, A/B rotation, version migration.
10. **Robustness:**
    - a random-stream fuzz test (no crash; every reply matches the reply grammar);
    - dispatch execution-time bound on the host (<50 µs p99.9);
    - a differential test of C `host_sim` vs `lens_sim.py` over identical scenario streams.

**HIL sequence:**
1. `fr7_emulator.py` ↔ `host_sim` (pty).
2. `fr7_emulator.py` ↔ ESP32-S3 via US232R: all scenarios, then a 24 h soak.
3. FR7 bring-up with the sniffer tap inline:
   - Lens Controller On → "Lens controller ready";
   - Web App slider, RM-IP500 joystick, IR remote;
   - 3 presets recalled with Zoom Sync On and Off, logging which DIRECT variant arrives;
   - camera Standby On→Off, controller power-cycle, camera power-cycle;
   - firmware 3.x/4.x check.

**Phase 2 exit criteria:**
- Host tests are green.
- The 24 h emulator soak shows max latency <2 ms and zero protocol errors.
- The FR7 matrix passes.
- The spec file is updated with the sniffed facts.

---

## Phase 3: Mechanical design (15 mm rod mount and 0.8 MOD drive)
CAD: **OpenSCAD + BOSL2** (`spur_gear(mod=0.8, teeth=…)`), parametric on the M-measurements, stored as text under `mechanical/`.

- **Gear geometry** (m 0.8, 20° PA, circular pitch 2.513 mm):
  - 40T pinion: PD 32.0 mm, OD 33.6 mm, root ~30.0 mm.
  - Centre distance a = 0.8·(40 + N_ring)/2. N_ring comes from the gear ring's PD (from the ring spec) or (ring PD / 0.8).
  - Keep a 32T variant for tight clearance.
- **Pinion:**
  - face width ≥6–8 mm;
  - 5 mm D-bore with an M3 set screw in a heat-set insert;
  - printed PA12 or PETG (100% infill on the teeth), or a bought alloy pinion.
- **Drive sizing from M6–M8:**
  - ratio = N_ring/40;
  - motor torque needed = T_ring_running·40/N_ring;
  - set IRUN so the motor torque is about 1.5× that;
  - motor revs across the throw = θ·N_ring/(40·360). Aim for ≥0.5 rev.
  - Run at 1/64 microstepping (TMC interpolation to 256) so a full sweep has roughly 10,000+ µsteps against 16,384 VISCA counts, which keeps crawls smooth.
  - 60 rpm at 1/64 = 12.8 kHz steps, which RMT handles easily.
- **Rod clamp:**
  - a two-rod bridge clamp at the M2 spacing; printed split bores 15.2 mm with M4 thumbscrews into heat-set inserts;
  - PETG/PA-CF, 5 perimeters;
  - or a metal 15 mm clamp with only the arm printed (better stiffness, Decision 9).
- **Swing arm:**
  - pivots parallel to the lens axis on an M5 shoulder bolt with 2× 625ZZ bearings;
  - the NEMA 17 plate (31 mm M3 pattern, 22 mm boss) sits at radius r_arm, so the pinion swings into the ring;
  - preload comes from an extension spring with an adjustable anchor; use just enough force that the pinion doesn't skip at the set stall current (do not press the mesh hard [C]);
  - an adjustable hard-stop screw sets the minimum centre distance (paper-strip backlash test);
  - a cam lever disengages the pinion for manual zoom.
- **Encoder mount:** the magnet is glued to the motor's rear shaft (dual-shaft motor) or a printed cap; the AS5600 sits 0.5–3 mm from the magnet on a printed standoff. Option for v1.1: an idler gear on the ring for ring-side encoding.
- **Clearance and rigging:**
  - Check against M9 through the full pan/tilt range with the motor fitted, manually and with power off first.
  - Route the motor and RJ-45 cables along the pan axis with clamps and a slack loop; keep straps off the tilt axis [C].
  - Rebalance the head afterwards [C]. Check the added mass (~350 g) against the FR7 payload [U].
- **Print-and-fit iterations:**
  1. A rod clamp fit test.
  2. A pinion and ring mesh test.
  3. The full arm, then a 1,000-cycle full-range zoom soak with no tooth skip or clamp creep.

**Phase 3 exit criteria:** the mount survives the pan/tilt sweep and the 1,000-cycle soak, and initialization is repeatable to ≤ ±0.2° of ring across 20 re-inits.

---

## Phase 4: Integrated v2 PCB (after v1 passes)
This phase starts only when v1 has passed Phases 1–3 on the FR7 and the bench facts (direction, swing, timing) are frozen. The KiCad board carries:
- the ESP32-S3-WROOM-1 module;
- isolated RS-232 (ADM3251E or ISO7721 + MAX3232E), with JP1 kept as 0 Ω pads;
- LMR33630 buck, LM74700 ideal diode, TVS and bulk capacitance;
- TMC2209 (QFN) with a thermal pad;
- the MT6701 on the motor-back board;
- persistence in onboard NVS (or FRAM, if the Phase 2 latency stats show flash stalls);
- test points on every net in the wiring map;
- a 2 mm+ isolation slot.

It may add a 19.5 V tap input if Decision 2 changes. The firmware change is one new `board_pins.h`.

---

## Decisions (recommended defaults accepted 2026-12-04)
1. **Build path:** modular v1 on **ESP32-S3-DevKitC-1-N8R8**. RP2040/RP2350 remains the fallback only if ESP32-S3 timing fails.
2. **Power:** **standalone 12 V 2 A adapter + galvanically isolated RS-232**. No FR7 19.5 V tap in v1.
3. **Persistence:** ~~I2C FRAM~~ → **onboard ESP32-S3 NVS** (changed 2026-12-05). Writes are timed to safe windows; FRAM is the fallback if late replies appear.
4. **Skill updated** with the DG §4.7/§7 findings: done 2026-12-04, and the `.skill` package is rebuilt.
5. **Rent a CDM-SFR** for one afternoon of passive sniffing with `tools/fr7_passive_sniffer.py`, if a rental is available. It is optional, and the open timing items can also come from sniffing our own controller.
6. **Sniffer hardware:** **two true RS-232 USB adapters, receive-only** (~$30), as wired in `tools/README.md`. No Saleae for now.
7. **Wi-Fi:** **off in v1**. Jog, teach limits and diagnostics go over the USB console.
8. **VersionInq identity:** vendor **0000h**, model **0001h**, ROM = firmware version, sockets 02. Watch whether the camera rejects it.
9. **Mechanics:**
   - a **metal 15 mm rod clamp + printed swing arm**, with a 0.8 MOD 40T pinion;
   - the lens model, ring OD, throw angle and ring torque come from Phase 0 measurements M6–M10;
   - the calibration mode (hard-stop homing vs taught limits) follows from M10.
10. **Baud target:** **38784 (+1.0%)**. Re-check it against the camera's measured baud (Phase 0 step 5) before freezing it.
11. **Repo hygiene:** `git init` is done. The skill's reference files are moved into `references/`.

## Phase 0 gates (measurements deferred 2026-12-05)
Phase 0 measurements are postponed; Phases 1–2 proceed on defaults. **Stop before any of these steps until `docs/measurements.md` has the value:**

| Gated step | Needs | Get it from |
|---|---|---|
| First connection of anything to the FR7 | TX/RX pin direction, voltage swing; **decide on the GPIO43 ROM boot banner** (the ESP32-S3 prints at 115200 on UART0 TX at every reset: accept it, move VISCA off 43/44, or disable ROM printing via eFuse) | `tools/README.md` steps 2–3; `firmware/include/hardware/pins.h` |
| Buying the gear ring; designing or printing the mount | ring OD (M6), rod spacing/height (M2–M5), clearance (M9) | PLAN Phase 0.2 table |
| Setting motor run current (IRUN) | ring torque (M8) | M8 → `run_current_ma` in `firmware/components/motion_core/src/motion_core.c` (`motion_params_defaults`, now a PROVISIONAL 400 mA) |
| Gear ratio and soft limits | throw angle (M7), ring teeth (M6) | M6/M7 → `gear_ratio` (PROVISIONAL 2.8) and `soft_margin_ring_deg` (PROVISIONAL 1.5°), same file |
| Freezing the baud rate | camera's measured baud | README step 3 |
| Making hard-stop homing the *only* calibration mode | hard stops yes/no (M10) | M10 |
| Final timeout values | real poll interval | README step 3 or sniffer |

Still needed from you, as Phase 0 measurements: the lens model and M1–M11, and the electrical readings in `tools/README.md`. Record them in `docs/measurements.md`.


---

## Appendix A: Developer Guide §4.7 / §7 visual review (2026-12-04)
Source: `docs/Developer-Guide-for-3rd-Party-Lens-Controller_V1.00.pdf`, pages 30 and 34–49, rendered and read visually. The guide is publicly available from [Sony's developer resources page](https://pro.sony/ue_US/product-resources/knowledge-panel/developer-guide-3rd-party-lens-controller); its "CONFIDENTIAL" page stamp is only a header. Everything below is a paraphrase.

### A.1 §4.7 exclusivity matrix: **CONFIRMED**
Rows are the **new** command and columns are the command **already running**. The orientation is checked against §7.5.2.2, where a DIRECT is accepted while speed zoom runs. "Move" means standard, variable and high-res speed zoom. **Y** = execute; if it moves in the same direction, keep moving without stopping. **Y\*** = execute after one automatic stop. **N** = `90 6z 41 FF` (not executable).

| New ↓ \ Running → | idle | INIT | Move | Move HRS | DIRECT | DIRECT HRS | DIRECT MOVE TIME |
|---|---|---|---|---|---|---|---|
| OPTION UNIT INITIALIZE | Y | N | N | N | N | N | N |
| Move (std/var) | Y | N | Y | Y | N | N | N |
| Move HRS | Y | N | Y | Y | N | N | N |
| DIRECT | Y | N | Y\* | Y\* | Y\* | Y\* | N |
| DIRECT HRS | Y | N | Y\* | Y\* | Y\* | Y\* | N |
| DIRECT MOVE TIME | Y | N | Y\* | Y\* | N | N | N |
| OPERATION MODE | Y | Y | Y | Y | Y | Y | Y |
| OPERATION REVERSE | Y | Y | Y | Y | Y | Y | Y |

Consequences that **change the skill**:
1. **Every** speed zoom (not only HRS) during any DIRECT\* returns `41`.
2. DIRECT-MOVE-TIME is never overtaken and never overtakes another DIRECT\*. Both directions return `41`, but it may take over from a speed zoom.
3. INITIALIZE while anything is moving returns `41`. This is why the camera sends Zoom Stop first (§5.4).
4. Setting commands are always executable.
5. ZOOM STOP, INDICATION and ADJUSTMENT are **not in the matrix**. Their handling stays [I].

### A.2 Socket and completion semantics: **CONFIRMED** by the §7 diagrams
- **Speed zoom and Stop:** ACK and then Completion immediately; the motor keeps running (§7.2.1). This was [I] and is now [C].
- **DIRECT / DIRECT-HRS / MOVE TIME / INITIALIZE:** ACK now, Completion on arrival (§7.3.1, §7.4.1, §7.1). This was [I] and is now [C].
- **Overtake (§7.5.2.1):** DIRECT(#1) is running and DIRECT(#2) arrives. The controller sends ACK(#2), then **Completion(#1)**, and later Completion(#2). This was UNVERIFIED and is now [C]: the old socket closes with **Completion**, not Canceled.
- **Speed zoom → DIRECT (§7.5.2.2):** the speed zoom has already completed on socket 1, so the DIRECT reuses **socket 1**. This confirms the "lowest free socket" rule.
- **INIT during INIT (§7.5.1.1):** the second INIT gets `90 62 41 FF` on socket 2, and the first keeps running to Completion(#1).
- **Cancel (§7.4.3):** applies to DIRECT, DIRECT-HRS or MOVE TIME. The motor stops and the controller replies "Command Canceled" `90 6z 04 FF` with **no Completion**. This was already [C].
- **Status `s` (DG p.27, a text table):** s=1 during INIT/DIRECT\*, during speed zoom until an end is reached, and during retries including pauses between them. s=0 after failure, Cancel, IF_Clear, or reaching an end.

### A.3 §7.1 startup sequences: **CONFIRMED**, and they differ from the skill's assumed session
| Case | What the diagram shows |
|---|---|
| 1: camera on first, controller later | The camera loops OPTION UNIT STATUS polls **with no reply** while the controller is absent, which is normal. Controller power-on, then Network Change. Polls continue → reply "Uninitialized" → camera sends **INITIALIZE** → ACK … Completion → camera sends **DIRECT to its initial position** → ACK … Completion |
| 2: controller on first | Network Change is sent into the void; the controller waits. Camera boots → polls STATUS → Uninitialized → INITIALIZE → DIRECT to initial position |
| 3: camera Standby On→Off | The controller is already initialized and waits. Polls STATUS → reply "Initialized" → **no re-init**, only a DIRECT to initial position. **The controller must keep q=3 across camera standby** |
| 4: manual initialize from the UI | Same INITIALIZE → DIRECT sequence. The figure shows a STATUS reply of "Uninitialized" just before INITIALIZE, probably reused artwork; sniff to confirm. Either way, INITIALIZE must be accepted from any idle state |

Changes against the assumed session in `visca-protocol-spec.md` §10:
- **No Address Set, IF_Clear, VersionInq, MODE/REVERSE push or Zoom Stop appears in any startup diagram.** The text (§4.3) still says the camera sends IF_Clear before taking control, and §5.4 says Zoom Stop precedes a user-triggered init. Keep answering all of them, but **never depend on them**: the state machine must reach q=3 from STATUS poll → INITIALIZE alone.
- After INITIALIZE completes, the **camera** sends DIRECT to restore its remembered zoom. The controller only parks at Wide (0000h).
- The poll interval, timeout and retry count are **not given** anywhere. They stay Phase 0 sniffer items.

### A.4 §7.3/§7.4 preset recall: **CONFIRMED**
- **PTZ sync OFF:** **DIRECT or DIRECT-HRS** (the camera uses the preset's stored zoom position and speed). Pan/tilt and zoom are not synchronized.
- **PTZ sync ON:** **DIRECT-MOVE-TIME**. The camera computes the move time so zoom lands with pan/tilt.
- Manual absolute positioning from the user uses DIRECT/DIRECT-HRS (§7.3.1) or MOVE TIME (§7.4.1).

### A.5 Other text clarifications (not image pages, but missed by the earlier extraction)
- **MOVE TIME range:** minimum 000000h, maximum **not specified**. Treat 0 as "as fast as allowed" [I] and clamp very long times to a firmware maximum.
- **INDICATION Off (§4.6.12):** the LED may light or flash right after power-on and during firmware update. It must go dark on some trigger; Sony suggests the completion of INITIALIZE. This replaces "fully dark" in SKILL rule 12.
- **ZOOM POSITION on errors (§4.6.13):** fixed at 0000h if init failed. After a successful init followed by a fault, it **keeps updating** from the controller's best knowledge. It is constant when stopped and after a DIRECT arrives, and continuous while moving.
- **ADJUSTMENT:** the usable range is up to the maker; out of range → syntax error; persisted "at Command". The guide still doesn't say whether the camera ever sends it.

### A.6 Diff applied to the skill (Decision 4, done 2026-12-04)
| File / section | Change |
|---|---|
| `visca-protocol-spec.md` §4 Exclusivity | Replace the partial table with A.1; mark it [C] |
| `visca-protocol-spec.md` §8 rules 2, 4, 5, 6 | Mark [C]; rule 6 (overtake → Completion on the old socket) is now confirmed |
| `visca-protocol-spec.md` §9 state diagram | Add Ready → Initializing only when idle (INIT while moving → `41`); q persists across camera standby |
| `visca-protocol-spec.md` §10 session | Rewrite per A.3: no-reply polls before power-up; STATUS → INIT → camera DIRECT; Address Set/IF_Clear/settings are optional extras; add the Standby case; preset variants per A.4 [C] |
| `visca-protocol-spec.md` §7 timing | Keep "poll interval unspecified"; add that MOVE TIME max is unspecified |
| SKILL.md rule 7 | Replace with the A.1 consequences |
| SKILL.md rule 9 | Say the camera may never send Address Set; answer it if it comes |
| SKILL.md rule 12 | INDICATION Off semantics per A.5 |
| SKILL.md §6 checklist | Tick off: exclusivity matrix, overtake closure, speed-zoom Completion, preset DIRECT variants. Still open: poll interval/timeout, vendor ID, swing/direction, ADJUSTMENT/INDICATION usage, Case 4 artwork |
