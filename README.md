# ESP32-ICND2153-Panel

An ESP32 driver for HUB75-style RGB LED panels built on **ChipOne ICND2153** PWM driver chips.

These panels have the familiar HUB75 connector, but they aren't ordinary shift-register panels. The ICND2153 stores the image in its own memory, generates brightness internally, and needs a command protocol plus a continuous clock to show anything. The popular ESP32 HUB75 libraries don't support them. This library does.

- **Hardware refresh.** The whole scan runs from DMA memory through the ESP32's I2S peripheral: no CPU time, perfectly even timing, no flicker.
- **Tear-free updates.** Draw a frame, then flip it. Uploads happen in the background while the panel stays lit.
- **Adafruit GFX drawing.** Text, shapes, bitmaps, fonts and rotation all work as usual.
- **Chaining.** Up to 8 panels on one chain, in any arrangement, with panels turned 180° where needed.
- **Steady dim colours during animation.** Brightness can be set with the chips' LED current instead of the image values (`gainBrightness`), which keeps dim colours from shimmering while frames update.
- **Same colours as ESP32-HUB75-MatrixPanel-DMA.** The colour mapping matches that library's 6-bit CIE mapping exactly, so a project can mix both panel types.
- **Familiar API.** `begin()`, `clearScreen()`, `flipDMABuffer()`, `setBrightness8()` and `color565()` work like they do in ESP32-HUB75-MatrixPanel-DMA, so existing sketches port with few changes.

> **Status: 0.3.2.** Built and tested on one panel model (below) with a classic ESP32, as a single panel and as a column of three chained panels. Panel size, colour order and orientation within a panel are currently fixed to that panel. Reports from other ICND2153 panels are very welcome.

## Tested hardware

| | |
|---|---|
| Panel | `NCSD-P2.5-96X48(2121)-24S-V2.1`: 96×48 pixels, P2.5, 1/24 scan |
| Column drivers | ChipOne ICND2153AP (6 per data line) |
| Row drivers | RUC7258D |
| Input buffer | MW245B |
| Controller | ESP32 DevKit V1 (classic ESP32, ESP32-WROOM-32) |

## Installation

1. Install **Adafruit GFX Library** from the Arduino Library Manager.
2. Download this repository as a ZIP, then in the Arduino IDE choose **Sketch → Include Library → Add .ZIP Library…**.
3. Open **File → Examples → ESP32-ICND2153-Panel → HelloWorld**.

## Wiring

The default pins match ESP32-HUB75-MatrixPanel-DMA's defaults, so existing HUB75 adapter wiring works unchanged.

| HUB75 | ESP32 | HUB75 | ESP32 |
|---|---|---|---|
| R1 | 25 | G1 | 26 |
| B1 | 27 | GND | GND |
| R2 | 14 | G2 | 12 |
| B2 | 13 | E | 33 |
| A | 23 | B | 19 |
| C | 5 | D | 17 |
| CLK | 16 | LAT | 4 |
| OE | 15 | GND | GND |

- **Power the panel from its own 5 V supply** and connect its ground to the ESP32's ground. The tested panel draws about 0.72 A at full white, full brightness.
- **GPIO12 is an ESP32 boot strapping pin.** If the board ever fails to boot with the panel connected, move G2 to a free pin such as 21 and pass custom pins (below).
- **Data, LAT, OE and CLK** can be any output-capable GPIO; they're routed through the GPIO matrix.

Custom pins:

```cpp
static const ICND2153Pins pins = {
  25, 26, 27, 14, 21, 13,   // R1 G1 B1 R2 G2 B2
  23, 19, 5, 17, 33,        // A B C D E
  4, 15, 16                 // LAT OE CLK
};
ICND2153PanelDMA panel(pins);
```

## Chaining panels

Connect the ESP32 to the first panel's input, then a HUB75 ribbon from each panel's output to the next panel's input. Tell the constructor how the panels are arranged; the drawing canvas becomes one big screen.

```cpp
ICND2153PanelDMA panel(ICND2153_DEFAULT_PINS, 2, 1);   // 2 wide x 1 high: a 192x48 canvas
```

By default chain panel 0 (the one the ESP32 is plugged into) is the top-left tile, panel 1 the next one to the right, and so on row by row. If your ribbons run differently, or a panel is mounted upside down, place each panel yourself:

```cpp
panel.setPanelPlace(0, 1, 0, false);   // chain panel 0 is the right-hand tile
panel.setPanelPlace(1, 0, 0, true);    // chain panel 1 is the left-hand tile, turned 180 degrees
```

The ChainTest example shows numbered tiles and prints the right `setPanelPlace()` lines for your setup. Each panel needs its own 5 V feed (about 0.75 A each at full white), all grounds joined. Up to 8 panels.

Tested: three panels in a column (96×144), wired from the bottom up with the middle panel turned 180°. Each upload carries three times the data: continuous animation there ran at about 6 frames per second with two upload passes and about 10 with one (`doubleUpload = false`). Since 0.3.2 builds slices about twice as fast, one pass runs at about 15 (upload 42 ms, of which 29 ms building, plus the sketch's own drawing).

## Usage

```cpp
#include <ICND2153PanelDMA.h>

ICND2153PanelDMA panel;

void setup() {
  panel.begin();
  panel.setBrightness8(128);
}

void loop() {
  panel.clearScreen();
  panel.setCursor(4, 8);
  panel.setTextColor(panel.color565(255, 255, 255));
  panel.print("Hello");
  panel.flipDMABuffer();   // returns at once; the upload happens in the background
  delay(100);
}
```

### API

| Call | What it does |
|---|---|
| `ICND2153PanelDMA(pins, panelsWide, panelsHigh)` | Pins (default `ICND2153_DEFAULT_PINS`) and the panel arrangement (default 1 × 1). |
| `setPanelPlace(i, tileX, tileY, rotated180)` | Where chain panel `i` sits on the canvas, and whether it's turned 180°. |
| `panelCount()` | Number of chained panels. |
| `begin()` | Allocates buffers, starts the DMA refresh and the upload task, shows a black frame. Returns `false` if out of DMA memory. |
| Adafruit GFX calls | Draw into an off-screen buffer: `drawPixel`, `fillRect`, `print`, `drawRGBBitmap`, `setFont`, `setRotation`, and so on. |
| `flipDMABuffer()` | Hands the finished drawing to the panel and returns immediately. Safe to call from timer callbacks. If frames arrive faster than they can be uploaded, the newest one wins. |
| `show()` | Same as `flipDMABuffer()`, but waits until the new frame is on screen. |
| `clearScreen()` | `fillScreen(0)`. |
| `setBrightness8(0-255)` | Sets brightness and re-sends the frame on screen. |
| `setBrightness(0-255)` | Sets brightness for the next flip. |
| `color565(r, g, b)` | Packs 8-bit RGB into the 16-bit colour Adafruit GFX uses. |
| `lastUploadUs()`, `lastBuildUs()` | How long the last upload took, and the part of it spent building slices. |
| `uploading()` | True while a frame is waiting or being uploaded. Render the next frame meanwhile and flip once it's false, so no frame is dropped. |
| `frameRow(y)`, `frameReady()` | With `singleBuffer`: write the next frame's rows directly (RGB565, whole display width), then send it. Only while `uploading()` is false. |
| `gainActive()`, `dimRangeActive()` | Which brightness path is in use: the gain set by `gainBrightness` (0 = not in use), and whether the low-current range is on. |
| `setTaskPriority(p)` | Changes the upload task's priority, also after `begin()`. |
| `setRegister(i, r, g, b)` / `getRegister(i, c)` | Advanced: chip configuration registers, see below. |
| `setGrayFloor(n)`, `getGrayFloor()` | Advanced: minimum level for lit LEDs, 0–4095 (default 0 = off). See `grayLift`. |

### Settings (set before `begin()`)

| Setting | Default | Notes |
|---|---|---|
| `busMHz` | 20 | I2S word clock: 5, 10 or 20 MHz. The panel's GCLK runs at half this. |
| `uploadParts` | 0 (auto) | The image is uploaded in this many slices through one reused buffer: 1, 2, 3, 4, 6, 8, 12 or 24. 0 picks 4 per panel (4 for one panel, 8 for two). Fewer slices are faster but need more DMA memory. |
| `doubleUpload` | true | Writes the image twice per update. Steadier on the single-panel test (with gray-scaled brightness). One pass halves the upload time: on the three-panel column, about 10 frames per second instead of 6. |
| `settleMs` | 60 | With `doubleUpload` off: when no new frame arrives within this many milliseconds, the last frame is written once more to the chips' other image buffer, so a paused animation doesn't jitter between it and the frame before. 0 = off. |
| `pipelineUpload` | true | Builds the next slice while the current one plays. Faster, but needs one more slice buffer (up to ~18 KB of DMA memory); falls back if the memory isn't there. Set false to leave memory for Wi-Fi/HTTPS. |
| `singleBuffer` | false | Keeps one frame buffer instead of three (saves two frames: 18 KB per panel). The Adafruit GFX calls then draw nothing; use `frameRow()` / `frameReady()`. For sketches that render into their own buffer anyway. |
| `useDimRange` | true | Below `dimRangeBelow`, use the chips' low-current range with the image scaled up per colour. Removes flicker at low brightness, with a slight colour shift. |
| `gainBrightness` | false | Set brightness with the chips' current gain instead of scaling gray values, so dim colours keep full PWM and don't shimmer during animations. Covers brightness down to about 20 (`gainMin` 40); below that the gray-scaling path takes over. `gainExponent` (1.38) and `gainMin` were measured on the tested panel. Low gain tints white slightly yellow, like the low range. Recommended. |
| `grayLift` | false | With `setGrayFloor()`: shift every lit level up so the darkest sits at the floor, instead of raising only the levels below it. Keeps dark gradients distinct while still avoiding the tiny levels that shimmer during animations. New in 0.3.0 and less tested than the clamp. |
| `dimRangeBelow` | 28 | Brightness below which `useDimRange` switches to the low range (capped at the smallest ratio × 255). |
| `dimRangeRatio[3]` | 0.248, 0.235, 0.227 | Low/normal output per LED colour {R, G, B}, used by `useDimRange`. Measured on the tested panel. |
| `vsyncOnUpdate` | false | Sends VSYNC at the start of each update. On makes animations tear. |
| `clkInvert`, `swapWords` | false, true | Low-level I2S options. Leave as is unless the image is garbled. |
| `taskCore`, `taskPriority` | 0, 1 | Where the background upload task runs. |

## Resource use

- **Peripherals:** I2S1 and its DMA.
- **RAM:** about 65 KB for one panel. That's the DMA buffers and descriptors (~34 KB), the drawing buffer and two frame snapshots (~27 KB), and the upload task's stack (4 KB). Each extra panel adds about 27 KB of frame buffers (9 KB with `singleBuffer`); the DMA buffers grow with the slice size, so more `uploadParts` keeps them small. `pipelineUpload` adds one more slice buffer.
- **CPU:** the refresh uses none. Each update builds the frame's slices on core 0, at low priority, and waits (asleep) while each one plays. Building is most of the time: on the three-panel column (one pass, 24 slices) about 29 ms of a 42 ms upload; 58 of 74 ms before 0.3.2. `lastUploadUs()` and `lastBuildUs()` report it.

## How it works

The ICND2153 is a "first group" SPWM driver in board707's classification: brightness timing (PWM) and row switching are both driven by pulses on the OE pin, which acts as the chip's grayscale clock (GCLK).

- **Refresh:** one full scan frame lives in DMA memory and loops forever. Per row, it sets the A–E row address, waits a few clocks, then sends 138 GCLK pulses. Every pin change is one 16-bit word streamed by I2S in parallel (LCD) mode, so timing is exact.
- **Updates:** `flipDMABuffer()` copies the drawing into a pending buffer and wakes the upload task. The task swaps that frame in whole, converts it to the chips' 14-bit grayscale words, and builds the upload in slices. Each slice is spliced into the refresh loop at a frame boundary and played once by the DMA, with GCLK pulses woven in so the panel stays lit. The CLK pin is the I2S word clock, so it runs continuously; that's harmless, because nothing is latched without LAT.
- **Colours:** RGB565 is expanded the same way as ESP32-HUB75-MatrixPanel-DMA does it, then each channel goes through the CIE 1931 lightness curve into 64 steps. The table is identical to that library's `lumConvTab_6bit`; any channel value of 19/255 or more lights its LED. Brightness then scales everything evenly.

## What we learned about the ICND2153

The public datasheet leaves most of this out, so here's everything this driver relies on. "Tested" means verified on the panel above.

### Commands

Commands are sent by holding LAT high for a number of CLK rising edges:

| LAT clocks | Command |
|---|---|
| 1 | Data latch (last bit of each 16-bit word) |
| 2, 4, 6, 8, 10 | Write configuration register 1–5 (LAT high for the last N clocks of the 16-bit-per-chip write) |
| 3 | VSYNC |
| 12 | Enable outputs |
| 14 | Pre-activate (sent before each register write) |

The setup sequence is: pre-activate, enable outputs, VSYNC, then each register preceded by pre-activate. Registers are written in the order 2, 4, 6, 8, 10 latch clocks.

### Registers

| Write (LAT clocks) | Value | Notes |
|---|---|---|
| 2 | `0x0008` | From board707's DMD_STM32 |
| 4 | `0x1770` | Bits 8–12 = scan lines − 1 (`0x17` = 24) |
| 6 | `0x67FF` | **Tested.** The LED current. Bit 9 is the current range (`1` normal, `0` low: about 24% of the normal output, measured per colour: red 0.248, green 0.235, blue 0.227); this matches the datasheet's `cfg2[9]`. Bits 1–8 are an 8-bit current gain (the datasheet's "8-bit current gain, 12.5%–200%"): light output follows about (gain/255)^1.38, and below a gain of about 40 green and blue fade out before red (30: blue fading, 20: only red left), with a slight yellow tint from 40 down, like the low range. Full gain gave 0.72 A at full white. The `0x40` bit (bit 14) must stay set (clearing it gives a full-on fault state), and the other high bits should stay as they are: `0x41` instead of `0x65` in the high byte made unlit LEDs glow brown. Bits 10–13 showed no measurable effect on brightness or flicker, though in the STP1612PW05, which these chips reportedly copy, bits 11–12 are a PWM counting mode and bit 10 the data sync mode. |
| 8 | `0x40F7` | No measurable effect from the variations tried |
| 10 | `0x0040` | No measurable effect from the variations tried |

### Timing and data

- **138 GCLK pulses per row are required.** 96 and 80 lose row sync. That fits 128 brightness clocks plus 10 for row switching.
- **Grayscale is 14-bit.** The top 2 bits of each 16-bit word must be 0.
- **Data is shifted MSB first,** one 16-bit word per output channel. The image is sent row by row; within a row, channel by channel, with one word per chip in the chain for each channel. The last bit of the last chip's word gets the 1-clock data latch.
- **GCLK must not have gaps within a frame.** Jittery software-generated GCLK flickers visibly, which is why this driver uses DMA.
- **Updates:** two upload passes, each ending with VSYNC, with no VSYNC at the start of an update. The very first upload after power-on does include the start VSYNC. Other combinations froze the image, showed frames out of order, or tore during animations.
- **Scan rate:** one scan frame (24 rows × 286 words) takes 343 µs at the 20 MHz word clock, 2914 frames per second. The chip's 14-bit PWM cycle spans 128 scan frames (7 bits within a row's 128 brightness clocks, 7 across frames), about 44 ms, so the lowest levels light only a few times per cycle, about 23 Hz.

### Low-level shimmer (what we found, and the fix)

Dim colours can shimmer on these panels while the screen animates. This took a while to pin down, so here is everything we measured, on one panel unless noted (the FlickerLab example has all the test commands):

- **Static images never flicker,** at any brightness, with any of the methods below. The shimmer only appears while frames are being updated.
- **The cause: every upload disturbs pixels with very small gray values,** even pixels whose data hasn't changed. Bright pixels don't show it. With brightness done the usual way (scaling the image values), a dim screen is made of small values, so it shimmers from brightness 28 up, most visibly on dim edges and shadows, and only barely above 77. Below 28, `useDimRange` already kept it steady.
- **The upload protocol isn't the problem.** Leaving VSYNC out, holding it to a PWM-cycle boundary (cycle 64, 128 or 256), starting uploads at a cycle boundary, or skipping the per-upload setup sequence all made it the same or worse. One data pass instead of two was worse on the single panel.
- **A faster clock doesn't help.** 26.7 MHz ran cleanly with no visible difference from 20 MHz; asking for 40 MHz gave about 32 MHz and a garbled image (CLK is the I2S word clock, and the chips' data clock is rated to 25 MHz). Keep `busMHz` at 20.
- **The fix: set brightness with the LED current.** With `gainBrightness = true`, image values stay full-scale and `setBrightness()` lowers the chips' 8-bit current gain instead (register 6, above). Dim colours keep long PWM pulses and stay steady. Matched by eye: gain 100 = brightness 70 and gain 155 = brightness 128 by scaling, which fits light ∝ (gain/255)^1.38 at both points. Below about brightness 20 (gain 40) colours start to drop out, so the driver falls back to the low-current range there, which is also steady.
- **Dark colours in the artwork itself** (a night sky, faint glows, shadows) are small values at any brightness, so the gain alone can't fix them. On a three-panel column showing an animated scene, a gray floor of 800 (`setGrayFloor(800)`) was needed before they were steady. `grayLift` shifts every lit colour up by the floor instead of raising only the darkest ones, so dark gradients stay distinct.

In short, for animated content: `gainBrightness = true`, and if the artwork has very dark tones, a gray floor (around 800) with `grayLift = true`.

### Two image buffers and one-pass uploads

Each chip keeps two image buffers and shows them in turn, and every upload writes one of them. With `doubleUpload = false` (about 10 instead of 6 frames per second on the three-panel column) the other buffer still holds the frame before. While frames keep coming this never shows. When they pause, for example while the sketch is busy with a slow HTTPS request on the same core, the panel can show the new frame and the previous one in turn, and the animation jitters back and forth. The settle pass fixes it: when no new frame arrives within `settleMs` (60 ms) of a one-pass upload, the same frame is written to the other buffer too. It costs one extra upload per pause and nothing while frames keep coming.

### Wi-Fi alongside the panels

Tested on the three-panel column, with the ESP32 fetching data over HTTPS every minute:

- **The refresh doesn't disturb Wi-Fi.** The I2S clock and the ribbon cables run all the time, even with the panels dark. With the problem below fixed, the board ran for hours with no failed connections at -60 to -70 dBm.
- **Not the panel, but worth knowing:** on a UniFi network the ESP32 lost all traffic for 1–3 minutes about every 30 minutes, while it still reported Wi-Fi as connected (even plain connections to the router failed). One dropout logged `wifi:Invalid MMIE`. Turning off the ESP32's management-frame protection (PMF, 802.11w) ended the dropouts: set `pmf_cfg.capable = false` in the station config before connecting (the Arduino core turns it on in `WiFi.begin()`). Networks that require PMF (WPA3) won't accept the board with it off.
- **Power:** the panels draw about 0.72 A each at full white and full gain, so three panels stay around 2.2 A at most. The LED current follows the gain setting, so `gainBrightness` at lower brightness draws less.

### Tested-panel specifics (currently fixed in code)

- **Colour pins are rotated:** the R pin drives blue LEDs, G drives red, and B drives green.
- **The image is mounted upside down,** and the 16 channels run in reverse within each chip.
- **Rows use plain binary A–E addressing,** with 24 scan lines and two data groups (top and bottom half).
- **Peak brightness is about two-thirds** of a comparable Waveshare HUB75 panel. That's set by the panel's current resistors, not the driver.

## Known limitations

- 96×48 panels with the layout above only; other panel sizes are planned.
- Classic ESP32 only (I2S parallel mode). ESP32-S3 support would need the LCD_CAM peripheral.
- A brief splash stutter can appear while Wi-Fi starts up, mostly right after flashing. Wi-Fi's start-up work briefly delays the upload task on core 0.
- Dim colours shimmer slightly while an animation runs unless `gainBrightness` is on (and, for very dark artwork, a gray floor). See [Low-level shimmer](#low-level-shimmer-what-we-found-and-the-fix). Static images are unaffected.
- With `gainBrightness`, white turns slightly yellow at the lowest gains (about brightness 20–40). A per-colour gain correction is possible through `setRegister()` but not built in yet.
- Below `dimRangeBelow` the low-current range shifts colours slightly (`useDimRange = false` keeps true colours, but low levels flicker).

## Credits

This driver builds on other people's reverse-engineering work:

- **[board707/DMD_STM32](https://github.com/board707/DMD_STM32):** the FM6353/ICN2153 protocol, register values and 138-GCLK timing.
- **[CamelCaseName/HUB75Enano](https://github.com/CamelCaseName/HUB75Enano)** and its [ICND2153 write-up](https://gist.github.com/CamelCaseName/59bd58b002521df8daf4efca69d01e2e): the first public notes on driving these chips.
- **The SPWM panel discussions in [hzeller/rpi-rgb-led-matrix](https://github.com/hzeller/rpi-rgb-led-matrix/issues/1866):** datasheets, register maps and captures for many SPWM drivers.
- **ICND2153 datasheet (ChipOne, V1.4):** the current gain and range bits.
- **[ESP32-HUB75-MatrixPanel-DMA](https://github.com/mrcodetastic/ESP32-HUB75-MatrixPanel-DMA):** the reference for the ESP32 I2S parallel-mode setup and the CIE colour mapping this library matches.

Other ICND2153 projects: [JuPfu/hub75](https://github.com/JuPfu/hub75) (Raspberry Pi Pico) and [tamasfonak/pi-icnd2153](https://github.com/tamasfonak/pi-icnd2153) (Raspberry Pi).

## License

MIT, see [LICENSE](LICENSE).
