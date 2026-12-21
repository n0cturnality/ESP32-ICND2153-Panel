# Changelog

## 0.3.2

- **Uploads about 1.7× faster, no extra memory.** Building each slice (the frame converted to
  the chips' words, with the GCLK/row pattern woven in) took most of the upload time. Pixel rows
  are now looked up once per row instead of per pixel, the GCLK pattern is copied from the
  refresh frame (the same words, in the same order and word-pair swap) instead of being computed
  word by word, and words are written in pairs. The output is identical bit for bit (checked
  against 0.3.1 for 8, 12 and 24 slices, both word orders, GCLK on and off, and a rotated panel).
  On the three-panel column: building 58 → 29 ms, upload 74 → 42 ms, about 10 → 15 frames per
  second with one upload pass; memory unchanged.

## 0.3.1

- **Settle pass (`settleMs`, default 60):** with `doubleUpload` off, each upload fills only one
  of the chips' two image buffers, so when frames pause the panel could alternate between the
  new frame and the one before, and animation jittered back and forth. Now, when no new frame
  arrives within `settleMs` of a one-pass upload, the same frame is written to the other buffer
  too. `0` turns it off. Tested on the three-panel column.
- **README:** the two image buffers and one-pass uploads; Wi-Fi alongside the panels (the
  refresh doesn't disturb it; an ESP32 management-frame-protection dropout on UniFi networks and
  the fix); power for three panels.

## 0.3.0

- **Chaining:** up to 8 panels on one chain. The constructor takes the arrangement
  (`panelsWide`, `panelsHigh`), and `setPanelPlace()` sets where each chain panel sits and
  whether it's turned 180°. Tested with three panels in a column. New ChainTest example.
- **Steady dim colours during animation:** `gainBrightness` sets brightness with the chips'
  8-bit LED current gain instead of scaling the image, so dim colours no longer shimmer while
  frames update (`gainExponent`, `gainMin`, `gainActive()`). Off by default; recommended.
- **`grayLift`:** with `setGrayFloor()`, shifts every lit level up instead of raising only the
  darkest, so dark gradients stay distinct. `getGrayFloor()` added.
- **Faster, leaner uploads:** colour lookup tables when building the stream;
  `pipelineUpload` builds the next slice while one plays; frame buffers are allocated in
  chunks in `begin()`; `singleBuffer` with `frameRow()` / `frameReady()` keeps one frame buffer.
- **`uploading()`** for animations that render the next frame while one uploads;
  `lastBuildUs()`, `setTaskPriority()`, `uploadCore()`, `benchBuild()` for diagnostics.
- **README:** the ICND2153 current gain and range bits of register 6, the scan rate and PWM
  cycle, and the full low-level shimmer investigation. New FlickerLab example with the test
  commands used.

## 0.2.0

- Flicker-free low brightness with the chips' low-current range (`useDimRange`).

## Earlier

- First release: one 96×48 panel, I2S DMA refresh, background uploads, Adafruit GFX.
