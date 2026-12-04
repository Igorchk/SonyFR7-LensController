# Phase 0 bench tools

| File | What it does |
|---|---|
| `fr7_emulator.py` | Plays the **FR7 camera** (VISCA master) toward **our controller** and runs the DG §7 sequences. It checks every reply and the 10 ms deadline. |
| `fr7_passive_sniffer.py` | Receive-only, two-channel logger for live FR7 ↔ controller traffic, with ms timestamps, decoding, polling-cadence and latency statistics, and JSONL capture/replay. |
| `lens_sim.py` | Reference **controller** simulator, used to self-test the emulator on the desktop (pty) with no hardware. It supports fault injection. |
| `visca/codec.py` | Shared packet builders and decoders, the single source of truth for bytes. |
| `tests/` | `pytest` suite: codec, emulator vs simulator, fault injection, sniffer analysis and live taps. |

```bash
python3 -m venv tools/.venv && tools/.venv/bin/pip install -r tools/requirements.txt
```

```bash
tools/.venv/bin/python -m pytest tools/tests -q
```

## Safety rules (read first)

1. **The emulator never connects to the FR7.** It *is* a camera. Two masters on one line would drive against each other. The emulator only connects to our controller.
2. **The sniffer is receive-only.** Wire only the adapter's **RXD** and **GND**. Insulate the adapter's TXD (DB9 pin 3) and never connect it. The script never writes.
3. On the OPTION port, touch only pins **1, 2, 4 and 5**. Put tape over terminals **3, 6, 7 and 8**: they carry tally lines, and shorting 7/8 or applying voltage to 3/6 is exactly what Sony warns against.
4. When anything is connected to a powered FR7, run the **laptop on battery**, or behind a USB isolator. This avoids a ground loop through the camera's GND.
5. Make every measurement on **screw terminals** of an RJ-45 breakout, never on the jack contacts. Use a short, straight (non-crossover) patch cable.

## Checking FR7 OPTION pins 1, 2, 4 and 5 before connecting any adapter

You need:
- a DMM;
- an oscilloscope with a 10× probe;
- an RJ-45 screw-terminal breakout with a ~30 cm straight patch cable;
- tape.

Record every value in `docs/measurements.md`.

**Step 0: prepare the breakout (camera not involved).**
1. Plug the patch cable into the breakout.
2. Beep out plug pins 1–8 to the terminals and label them. With the latch down and the contacts facing you, pin 1 is on the left; in T568B pin 1 is the white/orange wire.
3. Tape over terminals 3, 6, 7 and 8.

**Step 1: camera off.** Unplug DC, or PoE if that is how it's powered, and plug the breakout into OPTION. The DMM is on **Ω / continuity** (safe only while the camera is unpowered):

| Check | Expect | Why |
|---|---|---|
| pin 4 ↔ pin 5 | ≈ 0 Ω | both are GND |
| pin 4 ↔ camera chassis (metal) and ↔ DC brick barrel sleeve | record | shows whether OPTION GND is tied to chassis/earth (isolation decision) |
| pin 1 ↔ pin 4, pin 2 ↔ pin 4 | record | an RS-232 *receiver* input usually reads ~3–7 kΩ to GND, so that pin is probably the camera's RX. This is a hint only; step 3 decides |

**Step 2: camera on, DMM on DC volts, black lead on pin 4.** From here on, **never use Ω / continuity** again.
1. Technical > Lens Controller > Setting = **Off**. Measure pins 5, 1 and 2.
2. Set it **On**. The camera reboots. Wait until it's up and measure pins 1 and 2 again.

| Pin | Expect with Setting = On |
|---|---|
| 5 | 0.00 V (±0.05) |
| camera TX (expected pin 1) | **−5 to −12 V** idle (mark). Polling bursts may make the DMM read a little less negative |
| camera RX (expected pin 2) | ≈ 0 V (an undriven receiver input) |

**Stop** and don't go further if:
- any pin reads beyond ±15 V;
- pin 5 isn't 0 V; or
- both pins 1 and 2 sit at 0 V with Setting = On. In that last case use the scope first.

**Step 3: oscilloscope.**
1. **Before clipping on:** measure with the DMM between the scope's BNC shell and pin 4. Both DC and AC must be < 1 V. If not, use a battery scope or a differential probe.
2. Use a 10× probe with the **ground clip on pin 4 only**. Never clip ground to pin 1 or 2.
3. Set: DC coupling, 5 V/div, 1 ms/div, edge trigger **rising**, level **+1 V**, normal mode. Start bits swing from the negative idle up toward positive.
4. **Pin 1:** expect bursts.
   - Cursor the high and low levels.
   - At 20 µs/div, measure the narrowest pulse, which is one bit. The nominal value is **26.04 µs**, and the camera's baud = 1 / t_bit.
   - Optional: use the scope's RS-232 decode (38400, 8N1, **inverted** polarity). You should see `81 09 7E 04 4A FF` repeating, which is the STATUS poll.
   - At 50 ms/div (single or roll mode), measure the time between bursts. That is the **polling interval**.
5. **Pin 2:** expect a flat line at ≈ 0 V, because nothing drives it until a controller answers.
6. **Decision:** the pin with the negative idle and bursts is the **camera TX**. It goes to the sniffer's "cam" adapter RXD, and to our controller's receiver (JP1 in the default position if it is pin 1).

Leave Setting = On with nothing attached for as long as you like: the camera simply shows the controller as not connected or uninitialized.

## Wiring

USB-RS232 adapters are DTE with a male DB9: **pin 2 = RXD (in), pin 3 = TXD (out), pin 5 = GND**. Use an adapter with real ±V RS-232 levels, not a TTL cable.

**Emulator → our controller.** Our controller's RJ-45 J1 stands in for the FR7 port:

| Adapter DB9 | Controller J1 (OPTION side) |
|---|---|
| 3 TXD (emulated camera TX) | the camera-TX pin from step 3 (expected **1**) |
| 2 RXD | the other data pin (expected **2**) |
| 5 GND | **4** |

**Sniffer taps.** Put a 1:1 pass-through (two RJ-45 jacks wired straight on all 8 pins) between the FR7 OPTION port and the controller or the commercial unit:

| Adapter "cam" | Adapter "ctl" | Pass-through pin |
|---|---|---|
| DB9 2 RXD | — | camera TX (expected **1**) |
| — | DB9 2 RXD | controller TX (expected **2**) |
| DB9 5 GND | DB9 5 GND | **4** |
| DB9 3 TXD: **not connected, insulated** | DB9 3 TXD: **not connected** | — |

Each tap adds a ~5 kΩ receiver load. After connecting, confirm on the scope that both lines still swing beyond ±5 V.

## Running

Desktop self-test, with no hardware:

```bash
tools/.venv/bin/python tools/lens_sim.py --pty
```

That prints `serving on /dev/ttysNNN`. Then, in a second terminal:

```bash
tools/.venv/bin/python tools/fr7_emulator.py --port /dev/ttysNNN --scenario full
```

Run the emulator against the real controller. Start with the safe sequence, then go further:

```bash
tools/.venv/bin/python tools/fr7_emulator.py --port /dev/tty.usbserial-XXXX --scenario startup interface init --log docs/captures/emu.jsonl
```

```bash
tools/.venv/bin/python tools/fr7_emulator.py --port /dev/tty.usbserial-XXXX --scenario full --adapter-overhead-ms 1.0
```

Scenarios:
- `startup`
- `interface`
- `init`
- `standby`
- `speed`
- `direct`
- `preset_off`
- `preset_on`
- `cancel`
- `overtake`
- `exclusivity`
- `settings`
- `errors`
- `poll`
- `full`

`--help` lists the tuning options: poll interval, tolerances, timeouts, the MOVE TIME duration and the initial position.

Passive capture on the FR7:

```bash
tools/.venv/bin/python tools/fr7_passive_sniffer.py --cam /dev/tty.usbserial-A --ctl /dev/tty.usbserial-B --quiet-polls
```

```bash
tools/.venv/bin/python tools/fr7_passive_sniffer.py --replay docs/captures/sniff-YYYYmmdd-HHMMSS.jsonl
```

The emulator's `--log` output uses the same JSONL format, so `--replay` also works on it.

## Timing accuracy (the 10 ms deadline)

Host timestamps include USB latency. FTDI adapters buffer small packets for up to their **latency timer**, which is **16 ms** by default. To deal with it:
- Measure the overhead: jumper DB9 pin 2 to pin 3, run `fr7_emulator.py --port ... --calibrate-loopback`, then pass the suggested `--adapter-overhead-ms`.
- On Linux the timer can be lowered:

  ```bash
  echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
  ```

  On macOS it is not easily adjustable [U], so rely on the loopback calibration.
- The authoritative deadline check is the firmware's own RX-FF → TX timer and the GPIO 21 pulse pair on a logic analyzer (PLAN.md Phase 2). The host numbers are a screen, not proof.
