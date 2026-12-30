# Hardware notes — LSC HDMI Sync Box 1st generation (article 3017060)

Summary of the hardware facts the driver relies on (community findings from the
AmbiHack project documentation + measurements done on the box).

## Architecture

```
HDMI source ──► GSV2002 (HDMI splitter) ──► HDMI out (TV)
                        │
                        ▼
              ESP32-D0WD-V3 — samples the picture (ADC) → 16×16 RGB
                        │  SPI, mode 1, 1 MHz, CS delimits frames (~10 fps)
                        ▼
              BK7231N — receives 768-byte frames on SPI slave DMA
                        │  P0 (data through NOR gate) + P8 (strip enable)
                        ▼
                WS2811 strip — 28 sections, 84 LEDs (3 LEDs per IC), 12 V
```

- Board silkscreen: `A4E32MGS02KR_05`; stock ESP32 firmware `A4E32MGS02_V2.6.26`
  (ESP-IDF 4.4.1). The ESP32 has an authentication chip on its UART1 and will
  not boot without the stock module being present — so the ESP32 is kept as-is
  and stays the image source.
- Wi-Fi module: BK7231N (Tuya CBU). Stock BK7231N firmware id:
  `bk7231n_sc_bare_lamp_7_14_7_0_ll002` (the 7_14_7 is the zone split).

## Pins (BK7231N)

| Function | Pin |
|---|---|
| strip data (to NOR gate input) | P0 |
| strip enable (LOW = strip on) | P8 |
| SPI SCLK | P14 |
| SPI CS | P15 |
| SPI MOSI | P16 |
| SPI MISO (never read) | P17 |
| Wi-Fi reset button (3 s) | P6 |

The data pin goes through a NOR gate, so the **pin level is inverted** relative
to the WS2811 data line: idle = pin HIGH (line LOW), pulse = pin LOW.
Strip colours must be sent in **B, R, G** wire order.

## SPI protocol (ESP32 → BK7231N)

- SPI slave, **mode 1 (CPOL=0, CPHA=1), 1 MHz**, frame delimited by CS.
- Each frame is **768 bytes = 16×16 RGB** thumbnail (one RGB triplet per cell).
- About **10 frames per second**.
- On the SDK "new" side: `bk_spi_slave_dma_init(1000000, SPI_MODE_1)` +
  `bk_spi_slave_dma_xfer()` (see `spi_pub.h`). Note: the slave DMA path does
  **not** set the SPI pinmux — call `spi_4_line_gpio_configuration()` first.
- The driver maps the grid: left side = column 0 bottom→top, top = row 0
  left→right, right = column 15 top→bottom. Black frames (byte sum below a
  threshold) mean "TV off / no picture" and switch the strip off.

## Strip drive (bit-bang, ITCM)

The stock firmware pushes the strip with UART2 at 6.5 Mbaud / 6 data bits
(1 UART char = 1 WS2811 bit, '1' = 0x20, '0' = 0x3E). Re-using that UART
output worked colour-wise but produced random flicker on the first LEDs, even
with interrupts masked and the loop in ITCM — so this driver uses a **GPIO
bit-bang loop placed in ITCM** instead (method from the upstream WS2811BB
driver).

- GPIO register base `0x00802800 + pin*4`, bit 1 = output level.
- `HDMISync_SendRam` is `__attribute__((noinline, section(".text.HDMISync_SendRam")))`
  and called through a volatile function pointer; the linker scripts must map
  that section into `.itcm.code`.
- One loop iteration is ≈ 21 ns on the stock clock.
  Calibrated defaults: `n0h=4 n0l=11 n1h=11 n1l=4` → **1250 ns per bit**
  (800 kbit/s, within WS2811/WS2812 specs).
- `HDMISync_Calib` times 40 sends × 120 bytes × 8 bits with `rtos_get_time()`
  and reports the measured period + ps per iteration.

## Flash / OTA

- 2 MB SPI flash. The OTA slot that the stock bootloader actually uses is at
  **0x12A000** (not 0x132000 as in the SDK partition table).
- `/api/ota` accepts an RBL; the RBL header must be cleaned first
  (`tools/clean_rbl.py`): app-partition field zeroed, app name in the
  download-version field, header CRC32 (over 0x00..0x5B) at 0x5C.
- `/api/ota` answers `{"size":N}`; only reboot when `N` equals the image size.
  A truncated upload leaves the box unreachable — a power cycle makes the
  bootloader fall back to the previous image.
- Settings (zones, brightness, gamma, smoothing) are stored in EasyFlash
  under the key `HDMISYNC`.

## Sources

- [DeadMonkey428/AmbiHack](https://github.com/DeadMonkey428/AmbiHack) —
  `docs/findings.md` (SPI protocol, pins, ESP32 ADC channels, stock firmware).
- [OpenBK7231T_App PR #2312](https://github.com/openshwprojects/OpenBK7231T_App/pull/2312)
  and [OpenBK7231N PR #30](https://github.com/openshwprojects/OpenBK7231N/pull/30)
  — WS2811 bit-bang driver + ITCM linker section (NassimDIB).
- elektroda.com forum threads on the LSC HDMI sync box.
