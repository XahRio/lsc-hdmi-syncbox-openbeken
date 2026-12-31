# LSC HDMI Sync Box (3017060) — fully local ambilight with OpenBeken

Custom driver for the **first-generation LSC Smart Connect HDMI Sync Box**
(Action / Eurodomest, article **3017060**, based on a BK7231N + an ESP32 video
coprocessor). It replaces the Tuya cloud firmware with
[OpenBeken](https://github.com/openshwprojects/OpenBK7231T_App) plus this driver,
so the ambilight runs 100 % locally — no cloud, no app, no broker required.

Tested on a real box with a 65" TV.

## What the driver does

- receives the 16×16 RGB thumbnail frames (768 bytes) that the box ESP32 pushes
  to the BK7231N over SPI (mode 1, 1 MHz, CS delimits frames, ~10 fps);
- maps them onto the WS2811 strip sections — default **7 / 14 / 7 = 28**
  (left bottom→top, top left→right, right top→bottom);
- applies gamma and optional temporal smoothing;
- interpolates between incoming frames with a **fade engine** (60 ms by default,
  ~66 strip refreshes per second) so transitions look smooth despite the ~10 fps
  input;
- drives the strip with a **GPIO bit-bang from ITCM** (calibrated 1250 ns/bit) —
  P0 = data through the board's NOR gate, P8 = strip enable (LOW = on),
  wire order B, R, G;
- turns the strip **off when the TV is off / the picture is black** (frames
  whose byte sum is below a threshold are treated as black);
- adds a small **web settings page** (`/hdmisync`) and a JSON state endpoint
  (`/hdmisync/state`), plus console commands.

## Repository layout

```
driver/drv_hdmisync.c   the OpenBeken driver (drop into src/driver/)
driver/drv_hdmisync.h   its header
patches/                the 4 small edits needed in the OpenBeken tree
tools/clean_rbl.py      fix the RBL header so the box bootloader accepts OTA
tools/ota_upload.sh     upload to /api/ota, verify size, reboot
docs/hardware.md        hardware / SPI protocol notes used to write the driver
```

## Requirements

- LSC Smart Connect HDMI Sync Box **1st generation** (article 3017060,
  firmware 1.0.7, BK7231N, SPI flash 2 MB). The 2nd generation (3225765, BK7238)
  is a completely different device — this driver does not apply.
- An OpenBeken build for `OpenBK7231N_ALT` (Beken "new" SDK, `PLATFORM_BK7231N`
  + `PLATFORM_BEKEN_NEW`), e.g. the docker builder from the OpenBeken repo.
- The first flash must be done with
  [tuya-cloudcutter](https://github.com/tuya-cloudcutter/tuya-cloudcutter)
  (profile `lsc-3017060-hdmi-light-sync-box-v1.0.7`).

## 1. Flash OpenBeken the first time (cloudcutter)

Use tuya-cloudcutter with the profile `lsc-3017060-hdmi-light-sync-box-v1.0.7`
and its stock OpenBeken image (`OpenBK7231N_UG_1.18.322.bin`). Put the box in
pairing (AP) mode, then follow cloudcutter's prompts.

> Flashing replaces the stock firmware and there is no Wi-Fi backup of it.
> Do it at your own risk.

After the flash the box comes up as an OpenBeken access point
(`OpenBK7231N_xxxxxxxx`, 192.168.4.1). Configure your Wi-Fi (`SSID1` /
`Password1`, then reboot) and note the IP it gets on your LAN.

## 2. Build the firmware with the driver

Copy the driver files and make 4 small edits in your OpenBeken tree:

1. `src/driver/drv_hdmisync.c` + `src/driver/drv_hdmisync.h` — copy as-is.
2. `platforms/obk_main.mk` — add one line:
   ```make
   OBKM_SRC  += $(OBK_SRCS)driver/drv_hdmisync.c
   ```
3. `src/driver/drv_main.c` — `#include "drv_hdmisync.h"` and add the driver
   entry (see `patches/drv_main.c-entry.txt`).
4. **Linker, mandatory:** put the bit-bang loop in ITCM. In **both**
   `sdk/beken_freertos_sdk/build/bk7231n.lds` and `bk7231n_bsp.lds`, in the
   `.itcm.code` section (after `*(.text.intc_hdl_entry)`), add:
   ```
   *(.text.HDMISync_SendRam*)
   ```
   (see `patches/lds-itcm.txt`). Without this line the strip output is unstable.

Then build, e.g.:

```sh
make OpenBK7231N_ALT APP_VERSION=mybuild -j4
# -> output/mybuild/OpenBK7231N_ALT_mybuild.rbl
```

Check the symbol landed in ITCM:
`arm-none-eabi-nm bk7231n.elf | grep SendRam` → address `0x003ff0xx`.

## 3. Push your build (OTA)

OpenBeken serves `POST /api/ota` and `POST /api/reboot`.

**The RBL header must be clean** — the box bootloader rejects images whose RBL
header still holds build-tool residues (it then silently stays on the previous
firmware). Use the helper:

```sh
python3 tools/clean_rbl.py output/mybuild/OpenBK7231N_ALT_mybuild.rbl /tmp/mybuild.rbl mybuild_ALT
sh tools/ota_upload.sh <box-ip> /tmp/mybuild.rbl
```

`ota_upload.sh` only reboots when the JSON answer `{"size":N}` matches the file
size. **A truncated OTA (`size` < file size) leaves the box unreachable** — do
not reboot; cut the power for ~5 s: the bootloader falls back to the previous
firmware, then upload again (the retry usually goes through).

After the reboot, from the OpenBeken console (web UI or `/api/cmnd`) run once:

```
startDriver HDMISync
```

and persist it in `StartupCommand` so it starts at boot:
`StartupCommand "startDriver HDMISync"`.

## Commands

Settings in **bold** are saved to flash (EasyFlash); the others reset to their
compiled defaults at reboot.

| Command | Description |
|---|---|
| `HDMISync_Bright <0..100>` | **master brightness** |
| `HDMISync_Gamma <10..500>` | **gamma ×100** (200 = 2.0) |
| `HDMISync_Smooth <0..7>` | **temporal smoothing** (0 = off) |
| `HDMISync_ZoneSet <l> <t> <r>` | **strip split** left/top/right, `l+t+r <= 40` |
| `HDMISync_Fade <0..2000>` | fade time constant in ms (0 = instant, default 60) |
| `HDMISync_BlackSum <n>` | frame treated as black when byte sum ≤ n (default 2000 of 195 840 — measured TV-off junk frames sit around 600–900) |
| `HDMISync_Test r g b` | force one colour on the whole strip (debug) |
| `HDMISync_TestOff` | leave test / chaser mode |
| `HDMISync_TestIdx <i>` | light segment `i` only (white unless a Test colour is set) |
| `HDMISync_Walk <ms>` | chaser: one white dot walks 0→count-1 every `<ms>` ms |
| `HDMISync_Timing <n0h> <n0l> <n1h> <n1l>` | bit-bang timing (iterations), not persisted |
| `HDMISync_Calib` | measure the current bit timing (result shown in `/index`) |
| `HDMISync_Status` | print status to the log |

Send commands with `curl -X POST --data-binary "HDMISync_Bright 80" http://<box-ip>/api/cmnd`
or from the OpenBeken web console.

## Web UI

- `http://<box-ip>/hdmisync` — sliders (brightness, gamma, fade, black
  threshold), zone split (L/H/R), test buttons and a chaser button, live status.
- `http://<box-ip>/hdmisync/state` — JSON snapshot:
  `{"bright":100,"gamma":200,"fade":60,"blk":2000,"left":7,"top":14,"right":7,"frames":…,"zero":…,"sent":…,"test":0}`

Nothing special to configure — the page is served by the box itself.

## Calibrating the strip

**Zone split — the "chaser" method.**

The driver cuts the strip into three runs, in this fixed order:

| Run | Direction | Meaning |
|---|---|---|
| `left`  | bottom → top    | starts at the strip's **first** section (index 0) |
| `top`   | left → right    | |
| `right` | top → bottom   | ends at the strip's **last** section |

So mount the strip the way the kit intends: start at the **bottom-left**
corner of the TV, go **up** the left edge, **across** the top, then **down**
the right edge to the bottom-right corner.

The strip of the 1st-gen kit has **28 WS2811 sections** (84 LEDs, 3 LEDs per
IC, 12 V, 2.6 m). Send exactly as many sections as the strip has: the chain
silently ignores any extra slots, which shifts the whole mapping.

To find your numbers:

1. Start the chaser: command `HDMISync_Walk 500` (500 ms per step) — or the
   **Chenillard** button on the `/hdmisync` page (800 ms per step).
   One **white section** lights up and moves along the strip: index 0 = first
   section (bottom-left), then 1, 2, … up to the last section, then it loops.
2. Follow the white dot and count the steps, i.e. how many section-to-section
   moves between the corners:
   - `L` = bottom-left → top-left corner;
   - `T` = top-left → top-right corner;
   - `R` = top-right → bottom-right corner.
   Check: `L + T + R` must equal the number of sections on your strip (28 on
   the kit strip).
3. Apply the split (it is saved to flash):
   `HDMISync_ZoneSet L T R`
   Example for the kit strip mounted on a 65" TV: `HDMISync_ZoneSet 7 14 7`.
4. Stop the chaser: `HDMISync_TestOff`. The ambilight resumes with the next
   frame from the box.

Tips:

- `HDMISync_TestIdx <i>` lights just section `i` (white by default) without
  animation — handy to confirm a boundary: `HDMISync_TestIdx 0` must be the
  section at the bottom-left corner, and the last index (e.g. `27`) the one at
  the bottom-right corner. Leave with `HDMISync_TestOff`.
- If the dot disappears for a moment before the cycle starts again, you are
  sending more sections than the strip has → lower the split total until the
  dot moves continuously from the first to the last section.
- While the chaser runs, the normal ambilight is paused (that's the test
  mode); `HDMISync_TestOff` always gives it back.
- If the colours come out mirrored left/right, the strip is mounted the other
  way round (data flowing from the bottom-right corner): the driver assumes the
  kit's direction, starting bottom-left and going up — remount the strip that
  way.

The web page (`/hdmisync`) shows the current split (`left / top / right`
fields + OK button) so the same steps can be done with sliders instead of
commands.

**Bit timing.** Defaults `n0h=4 n0l=11 n1h=11 n1l=4` (≈1250 ns/bit) were
measured on the stock clock of this box. Symptoms of a bad timing: whole strip
white (too slow — bits read as 1) or random colours. Run `HDMISync_Calib` and
read the `tim … cal …` values in the index page; one loop iteration is ~21 ns
on this build, adjust the four numbers accordingly and once happy put them in
the driver defaults (`g_n0h` …).

## Notes & limits

- **~10 fps source.** The ESP32 sends ~10 frames/s; the fade engine smooths
  them but the real refresh rate of the colour information stays ~10 Hz.
- **HDMI 2.0 (18 Gbit/s, 4K@60, HDCP 2.2)**. 4K120/VRR of HDMI 2.1 sources do
  not pass through the box. HDR10/HDR10+ metadata pass through.
- **Only the box HDMI input is analysed.** Apps running inside a smart TV are
  invisible to the box — connect the sources (TV box, console, streaming stick)
  to the box, box → TV.
- **TV off / black screen.** When the TV is off the ESP32 keeps sending frames
  (mostly all-zero, sometimes nearly black junk); any frame with a byte sum
  below `HDMISync_BlackSum` is treated as black, so the strip switches off.
  A very dark scene with a tiny bright spot can also drop below the threshold —
  tune it if needed.
- The settings page is served on the box LAN without authentication, like the
  rest of the OpenBeken web UI.

## Credits

- [OpenBeken](https://github.com/openshwprojects/OpenBK7231T_App) (GPL-3.0) —
  the firmware this driver plugs into.
- The bit-bang method comes from the upstream `WS2811BB` driver work
  ([OpenBK7231T_App #2312](https://github.com/openshwprojects/OpenBK7231T_App/pull/2312),
  [OpenBK7231N #30](https://github.com/openshwprojects/OpenBK7231N/pull/30),
  NassimDIB).
- The SPI protocol / hardware layout of the box was documented by the community
  (DeadMonkey428/AmbiHack findings and the elektroda forum threads).
- [tuya-cloudcutter](https://github.com/tuya-cloudcutter/tuya-cloudcutter) — the
  initial exploit/flash tool.

## License

GPL-3.0 (same as OpenBeken, since the driver is built into its tree).
