# v1 BOM: order sheet

The full list, with part numbers and notes, is in [`BOM.csv`](BOM.csv). It was verified against distributor and manufacturer pages on 2026-12-05. Prices are approximate USD at quantity 1; re-check them in the cart.

| Group | Total | When |
|---|---|---|
| `controller` (C1–C25) | **~$93** | **Order now** (C1 MCU already owned: LilyGO T-Display-S3; C15 FRAM removed) |
| `bench` (T1–T2) | **~$28** | **Order now**: the emulator adapter for bench testing |
| `later` (L1–L4) | ~$116 | Only when the camera is available (sniffer, camera cable) |
| `gated` (G1–G3) | ~$40 | **Do not buy** until the Phase 0 measurements are in (PLAN.md "Phase 0 gates") |

## v1 final part choices (2026-12-05)

| Line | Part | Note |
|---|---|---|
| C1 | LilyGO T-Display-S3 (already owned) | ESP32-S3R8, 16 MB flash, 8 MB PSRAM |
| C10 | **Poyiccot RJ-45 screw-terminal breakout** | Replaces SparkFun PRT-00643 + BOB-00716; wire only pins 1, 2, 4, 5 |
| C11 | **BIGTREETECH TMC2209 V1.3** | Unchanged |
| C12 | **17HS8401B dual-shaft NEMA 17** | 48 mm, ~52 N·cm, 1.8 A rated; the rear shaft carries the encoder magnet |
| C13 / C14 | **Generic AS5600 I2C module + 6×2.5 mm diametric magnet** | Replaces Adafruit 6357; the magnet is often included |
| ~~C15~~ | **Removed: onboard ESP32-S3 NVS flash** | No FRAM. GPIO12/13 now serve the AS5600 only. See the timing note below |

### Timing note on dropping the FRAM
On the ESP32-S3 an internal-flash write pauses the flash cache on **both** cores. ESP-IDF 5.1 has no flash auto-suspend for this chip and its Winbond flash. A write can therefore delay a VISCA reply. A normal NVS entry write takes about a millisecond; an occasional page erase can take ~45 ms (rarely more).

The firmware mitigates this in three ways:
- It writes only when a setting or the calibration changes.
- It debounces each write by 500 ms.
- It starts each write right after a reply has been sent, in the gap before the camera's next poll.

The UART receive interrupt is in IRAM, so no bytes are lost. Late replies are counted in the diagnostic stats. If they ever show up, the fallback is the FRAM (the old `fram_store` design is in git history).

## Changes from the original PLAN.md BOM (found during verification)

| Was | Now | Why |
|---|---|---|
| TI MAX3232IN (DIP) | **SparkFun BOB-11189** (SP3232EB breakout) | TI no longer lists a DIP MAX3232. The breakout is ESD-hardened, runs at 3.3 V, has its capacitors on board, and costs $7. Alternative: Maxim MAX3232ECPE+ in DIP (~$15) |
| MCP1700-3302E | **MCP1702-3302E/TO** | The B0505S output rises at light load. The MCP1700 tolerates only 6 V in, while the MCP1702 runs up to 13.2 V. Also added a 1 kΩ dummy load |
| ADM3251E as a single-chip alternative | **Dropped** | It needs 4.5–5.5 V with its isolated supply, and its 5 V logic is not safe for the ESP32 |
| "2.5 kV barrier" | **~1.5 kVDC** | The B0505S module sets the limit [U]. That is plenty for ground-loop protection |
| AS5600 generic module | Adafruit 6357, then (2026-12-05) back to a **generic AS5600 module** + diametric magnet | Final choice: a cheaper generic module |

## Still to check when the parts arrive
1. ESP32 board revision: is the RGB LED on GPIO48 or GPIO38?
2. TMC2209: the UART jumper is set, and DIAG polarity (one source says stall = high, another says low).
3. ADuM1201 ordering guide: confirms 1 forward + 1 reverse channel.
4. B0505S datasheet: isolation rating and no-load output voltage.

## Sources
- [ADM3251E datasheet (ADI)](https://wcm-cce.cldnet.analog.com/media/en/technical-documentation/data-sheets/ADM3251E.pdf)
- [TI MAX3232 product page](https://www.ti.com/product/MAX3232)
- [MAX3232ECPE at DigiKey](https://www.digikey.com/en/products/detail/analog-devices-inc-maxim-integrated/MAX3232EEPE/1512691)
- [SparkFun BOB-11189](https://www.sparkfun.com/products/11189)
- [ADuM1200/1201 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/ADUM1200_1201.pdf)
- [Mornsun B0505S-1WR3 datasheet listing](https://www.radiolocman.com/datasheet/data.html?di=678259)
- [MCP1702-3302E/TO (RS)](https://sg.rs-online.com/web/p/voltage-regulators/0403850)
- [Bourns MF-R110 (Arrow)](https://www.arrow.com/en/products/mf-r110/bourns?region=nac)
- [Pololu D24V10F5](https://www.pololu.com/product/2831)
- [ESP32-S3-DevKitC-1-N8R8 (DigiKey)](https://www.digikey.co.uk/en/products/detail/espressif-systems/ESP32-S3-DEVKITC-1-N8R8/15295894)
- [Adafruit 1895 FRAM](https://www.adafruit.com/products/1895)
- [Adafruit AS5600 (6357)](https://learn.adafruit.com/adafruit-as5600-magnetic-angle-sensor/overview)
- [17HS4401S datasheet](https://datasheetspdf.com/datasheet/17HS4401S.html)
- [BTT TMC2209 wiki](https://global.bttwiki.com/TMC2209.html)
- [ESPHome TMC2209 wiring](https://esphome.io/components/stepper/tmc2209/)
- [FTDI US232R datasheet](https://www.farnell.com/datasheets/4020940.pdf)
