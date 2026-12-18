/*
  ESP32-ICND2153-Panel - FlickerLab

  Experiments on low-level flicker (the results are in the README, "Low-level shimmer").
  ONE 96x48 panel (set PANELS_HIGH below to 3 for the tower), classic ESP32, Serial Monitor
  at 115200 baud, line ending "Newline". Power: flat white at full brightness is about
  0.72 A per panel; the dim patterns draw little.
  Commands are words with space-separated arguments. Register values are hex, the rest decimal.

  Test image
    pat 0|1|2          0 dim ramps (grey/red/green/blue, input 0..120 in steps of 8)
                       1 dim "seasonal" colour blocks, each with a half-level centre
                       2 flat field (colour set with lvl)
    lvl <v> | lvl <r> <g> <b>   flat-field colour, 0-255 inputs
    bri <0-255>        image brightness = gray-value scaling (the library's setBrightness)
    floor <0-4095>     minimum gray level for lit LEDs (0 = off)
    gamma cie | gamma raw [mult]   raw: input v -> gray level v*mult (bypasses the CIE curve)
    only <n>           (several panels) 0 = image on all, n = only on tile n (1 = top)
    anim <fps>         moving dot on the top rows, re-uploading at this rate (0 = static)
    dimauto 0|1        library's automatic low-current range at low brightness (off here)
    gb 0|1             driver's gainBrightness: "bri" sets the LED current (gain) instead of
                       scaling gray values (falls back to gray scaling below about bri 20)

  Exp 1: brightness by current gain instead of gray scaling
    trim <hex> [<g> <b>]  register 2 low byte (one value for all colours, or R G B)
    range <0-3>           register 2 bits 8-9 (3 = normal "11", 1 = low "01")
    gain <0-255>          8-bit gain written at bit position gainpos (other bits kept)
    gainpos <0-2>         where gain sits in register 2: bits 0-7, 1-8 or 2-9 (default 1)
    Typical: "bri 255", then lower gain/range until it matches "bri 100" (use save/swap).

  Exp 2: GCLK speed (GCLK = word clock / 2, CLK/DCLK = word clock)
    clk <MHz>          5, 10, 13, 20 or 40. 40 tries div 2 x bck 1; if that fails try "clk 1 2"
    clk <div> <bck>    raw I2S dividers: word clock = 80 / (div * bck) MHz
    rate               measures scan frames/s (run with anim 0) -> real word clock, cycle Hz
    Changes the running clock directly; the library is still built for 20 MHz (only its
    ~1 us register-write pauses get shorter, which has been harmless).

  Exp 3: register bit hunt (watch pattern 0 or 2 while stepping)
    reg <i> <hex> [<g> <b>]  set register i (0-4)
    flip <i> <bit>           toggle one bit of register i (stays toggled)
    hunt <i>                 flip bit 0 of register i alone, then:
    n / p                    next / previous bit (the previous one is restored)
    hunt off                 end the hunt, restore register i
    regs                     all registers back to the driver defaults

  Exp 4: upload timing vs. the chip's PWM cycle
    upl 0   library default: each upload ends with VSYNC, whenever it happens
    upl 1   uploads without VSYNC (reproduces the tearing case)
    upl 2   no VSYNC; uploads start just after a PWM-cycle boundary
    upl 3   no VSYNC in the upload; one VSYNC sent alone exactly at a cycle boundary
    cycle <n>   PWM cycle length in scan frames (default 128: 14 bits = 7 in-row + 7 by frame)
    phase <n>   shift the boundary by n frames
    vsync 0|1   the library's VSYNC at the start of each update (vsyncOnUpdate)
    init 0|1    the setup sequence (pre-activate, enable outputs, all 5 registers) sent at
                the start of every upload; 0 = skip it (register changes then don't reach
                the panel until "init 1")
    dbl 0|1     second data pass per upload (doubleUpload); 0 = one pass
    Scan frames are counted exactly by a DMA end-of-frame interrupt, from the last VSYNC.

  Compare
    save 1|2 / load 1|2   store/recall brightness, registers, clock and upload mode
    swap <sec>            alternate slot 1 and 2 every <sec> seconds (0 = stop)
    ?                     status    help   this list
    reset                 restart the ESP32 (same as the EN button)
*/

// This sketch needs the driver's internals (DMA descriptors, register copies, gamma
// table), so it opens up the class's private section in this file only. Everything the
// driver header includes is included first, so nothing else is affected.
#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <vector>
#include <algorithm>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc.h"
#include "soc/i2s_struct.h"
#include "soc/gpio_sig_map.h"
#include "driver/gpio.h"
#if __has_include("esp_private/periph_ctrl.h")
#include "esp_private/periph_ctrl.h"
#else
#include "driver/periph_ctrl.h"
#endif
#if __has_include("esp_rom_gpio.h")
#include "esp_rom_gpio.h"
#else
#include "rom/gpio.h"
#endif
#include "esp_intr_alloc.h"
#if __has_include("soc/interrupts.h")
#include "soc/interrupts.h"
#endif
#if __has_include("soc/i2s_reg.h")
#include "soc/i2s_reg.h"
#endif
#ifdef I2S_OUT_EOF_INT_ST
#define I2S_OUT_EOF_BIT I2S_OUT_EOF_INT_ST
#else
#define I2S_OUT_EOF_BIT (1u << 12)
#endif
#define private public
#include "ICND2153PanelDMA.h"   // the working-copy driver, kept next to this sketch
#undef private

using P = ICND2153PanelDMA;
// Number of chained panels in a column. 1 = a single panel (default).
// For the three-panel tower set 3; the tables then place them as in ChainTest: panel 1
// (the ESP32's) at the bottom, panel 2 in the middle turned 180 degrees, panel 3 on top.
#define PANELS_HIGH 1
#if PANELS_HIGH == 3
const uint8_t START_TILE[PANELS_HIGH] = {2, 1, 0};          // tile 0 = top
const bool START_ROTATED[PANELS_HIGH] = {false, true, false};
#else
const uint8_t START_TILE[PANELS_HIGH] = {0};
const bool START_ROTATED[PANELS_HIGH] = {false};
#endif
ICND2153PanelDMA panel(ICND2153_DEFAULT_PINS, 1, PANELS_HIGH);
int onlyTile = 0;                  // with several panels: 0 = image on all, n = on tile n only

// ---------------------------------------------------------------- settings
int pattern = 0;
uint8_t flatC[3] = {24, 24, 24};
uint8_t bri = 100;                 // a typical brightness cap, so the problem shows at start
bool rawGamma = false;
uint16_t rawMult = 1;
int animFps = 0;
int clkDiv = 2, bckDiv = 2;        // 20 MHz, as begin() sets it
int uplMode = 0;
int gainPos = 1;
uint16_t defRegs[5][3], defReg2[3];

// ---------------------------------------------------------------- frame counting (ISR)
// Frame counter (DMA end-of-frame interrupt) for exp 4 and 'rate'. Set 0 to rule it out
// if the panel misbehaves.
#define FRAME_COUNTER 1
volatile uint32_t isrCalls = 0;
volatile uint32_t gTotal = 0;      // scan frames played since start (with GCLK)
volatile uint32_t sinceVs = 0;     // scan frames since the last VSYNC
volatile uint32_t boundarySeq = 0; // bumps at every cycle boundary
volatile uint32_t vsyncCount = 0;
volatile uint32_t cycleLen = 128, phaseOff = 0;
volatile bool armed = false;       // upl 3: send the held VSYNC at the next boundary
volatile bool inflight = false;    // upl 3: held VSYNC spliced, not yet played
bool uploadPending = false;
bool initOn = true;                // send the setup sequence with every upload

uint32_t aLoopA = 0, aLoopB = 0;
uint32_t sliceAddr[8]; int nSlice = 0;
uint32_t sliceFrames = 0;          // scan frames per upload slice (GCLK woven in)
uint32_t vsAddr[8]; int nVs = 0;
P::Chain held;                     // VSYNC alone, for upl 3
struct ChainFix { P::Chain *c; P::Desc *withVs; P::Desc *noVs; };
ChainFix fixes[8]; int nFix = 0;
intr_handle_t isrHandle = nullptr;

static inline uint32_t addr20(const volatile void *p) { return ((uint32_t)(uintptr_t)p) & 0xFFFFF; }
static inline uint32_t cyc(uint32_t frames) {   // position in the PWM cycle, after the phase shift
  const uint32_t C = cycleLen ? cycleLen : 1;
  return (frames % C + C - phaseOff % C) % C;
}

static void eofIsr(void *) {
  const uint32_t st = I2S1.int_st.val;
  I2S1.int_clr.val = st;                       // clear whatever fired, so it can't re-trigger
  if (!(st & I2S_OUT_EOF_BIT)) return;
  const uint32_t a = I2S1.out_eof_des_addr & 0xFFFFF;
  isrCalls = isrCalls + 1;
  if (a == aLoopA || a == aLoopB) {          // a refresh frame finished
    gTotal = gTotal + 1;
    sinceVs = sinceVs + 1;
    if (cyc(sinceVs) == 0) boundarySeq = boundarySeq + 1;
    if (armed) {
      // The next frame is starting now. If the cycle ends with it, splice the VSYNC chain
      // after it: there is almost a whole frame left before the DMA reads that link.
      P::Loop &cur = panel._cur ? panel._loopB : panel._loopA;
      if (a == addr20(cur.last) && cyc(sinceVs + 1) == 0) {
        P::Loop &nxt = panel._cur ? panel._loopA : panel._loopB;
        nxt.last->next = nxt.first;
        held.tail->next = nxt.first;
        cur.last->next = held.first;
        panel._cur ^= 1;
        armed = false;
        inflight = true;
      }
    }
    return;
  }
  for (int i = 0; i < nVs; i++)
    if (a == vsAddr[i]) { sinceVs = 0; vsyncCount = vsyncCount + 1; inflight = false; return; }
  for (int i = 0; i < nSlice; i++)
    if (a == sliceAddr[i]) { gTotal = gTotal + sliceFrames; sinceVs = sinceVs + sliceFrames; return; }
}

static bool isVsyncDesc(const P::Desc &d) {
  for (const P::Seg &s : panel._vsync) if ((const void *)d.buf == (const void *)s.p) return true;
  return false;
}

// Mark the end of the slice (and the VSYNC, if the chain has one) with EOF, so the ISR sees them
static void hookChain(P::Chain &c) {
  if (!c.d || c.n < 1 || nSlice >= 8) return;
  int last = c.n - 1;
  while (last >= 0 && isVsyncDesc(c.d[last])) last--;
  if (last < 0) return;
  c.d[last].eof = 1;
  sliceAddr[nSlice++] = addr20(&c.d[last]);
  if (last < c.n - 1 && nFix < 8) {
    c.d[c.n - 1].eof = 1;
    vsAddr[nVs++] = addr20(&c.d[c.n - 1]);
    fixes[nFix++] = {&c, &c.d[c.n - 1], &c.d[last]};
  }
}

bool installCounter() {
  const int fw = panel.frameWords();
  int finW = 0;
  for (const P::Seg &s : panel._finish) finW += s.n;
  sliceFrames = panel.gclkDuringUpload ? (uint32_t)((panel._partWords + finW) / fw) : 0;

  panel._loopA.last->eof = 1;
  panel._loopB.last->eof = 1;
  aLoopA = addr20(panel._loopA.last);
  aLoopB = addr20(panel._loopB.last);
  hookChain(panel._chFirst);
  hookChain(panel._chMid);
  hookChain(panel._chLast);
  hookChain(panel._chMidB);
  hookChain(panel._chLastB);
  if (!panel.makeChain(held, {&panel._vsync})) return false;
  held.tail->eof = 1;
  vsAddr[nVs++] = addr20(held.tail);

  I2S1.int_clr.out_eof = 1;
  if (esp_intr_alloc(ETS_I2S1_INTR_SOURCE, ESP_INTR_FLAG_LEVEL1, eofIsr, nullptr, &isrHandle) != ESP_OK) return false;
  I2S1.int_ena.out_eof = 1;
  return true;
}

// ---------------------------------------------------------------- upload gating
void pollUpload() {
  if (uploadPending && !panel.uploading()) {
    uploadPending = false;
    if (uplMode == 3) armed = true;      // data is in; VSYNC goes at the next boundary
  }
}
bool idleNow() { pollUpload(); return !panel.uploading() && !uploadPending && !armed && !inflight; }
void waitIdle(uint32_t ms = 1000) {
  const uint32_t t0 = millis();
  while (!idleNow() && millis() - t0 < ms) delay(1);
}
// Call right before anything that starts an upload
void gate() {
  if (uplMode < 2) return;               // the library queues and merges by itself
  waitIdle();
  if (uplMode == 2) {                    // start just after a cycle boundary
    const uint32_t s = boundarySeq, t0 = millis();
    while (boundarySeq == s && millis() - t0 < 1000) delayMicroseconds(10);
  }
}

// The first chain of every upload starts with the setup sequence (_init). Skipping it
// = starting that chain at its first data descriptor instead.
void setInit(bool on) {
  waitIdle();
  initOn = on;
  panel._chFirst.first = on ? &panel._chFirst.d[0] : &panel._chFirst.d[panel._init.size()];
}

void setUplMode(int m) {
  waitIdle();
  armed = false;
  uplMode = m;
  for (int i = 0; i < nFix; i++) {
    if (m == 0) {
      fixes[i].noVs->next = fixes[i].noVs + 1;   // re-link the VSYNC descriptor behind the slice
      fixes[i].c->tail = fixes[i].withVs;
    } else {
      fixes[i].c->tail = fixes[i].noVs;
    }
  }
}

// ---------------------------------------------------------------- drawing
uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return panel.color565(r, g, b); }

struct DimColour { const char *name; uint8_t r, g, b; };
const DimColour SCENE[8] = {
  {"night blue", 8, 16, 56}, {"pine", 10, 48, 24}, {"ember", 96, 40, 8}, {"plum", 56, 16, 56},
  {"teal", 8, 44, 48},       {"bark", 48, 28, 12}, {"slate", 32, 32, 40}, {"wine", 64, 8, 16}};

// The same 96x48 test image on each panel (tile 0 = top of the tower), so all three can be
// compared. "only <n>" lights just one of them.
void drawTile(int y0, int frame) {
  if (pattern == 0) {
    for (int k = 0; k < 16; k++) {
      const uint8_t v = k * 8;
      panel.fillRect(k * 6, y0 + 0, 6, 12, rgb(v, v, v));
      panel.fillRect(k * 6, y0 + 12, 6, 12, rgb(v, 0, 0));
      panel.fillRect(k * 6, y0 + 24, 6, 12, rgb(0, v, 0));
      panel.fillRect(k * 6, y0 + 36, 6, 12, rgb(0, 0, v));
    }
  } else if (pattern == 1) {
    for (int i = 0; i < 8; i++) {
      const DimColour &c = SCENE[i];
      const int x = (i % 4) * 24, y = y0 + (i / 4) * 24;
      panel.fillRect(x, y, 24, 24, rgb(c.r, c.g, c.b));
      panel.fillRect(x + 6, y + 6, 12, 12, rgb(c.r / 2, c.g / 2, c.b / 2));
    }
  } else {
    panel.fillRect(0, y0, P::PANEL_W, P::PANEL_H, rgb(flatC[0], flatC[1], flatC[2]));
  }
  if (animFps > 0) panel.fillRect(frame % 95, y0, 2, 2, rgb(160, 160, 160));
}

void drawPattern(int frame) {
  panel.fillScreen(0);
  for (int t = 0; t < PANELS_HIGH; t++)
    if (onlyTile == 0 || onlyTile == t + 1) drawTile(t * P::PANEL_H, frame);
}

void sendFrame(int frame) {
  drawPattern(frame);
  gate();
  panel.flipDMABuffer();
  uploadPending = true;
}

// Re-send the image on screen (registers / brightness / floor changed)
void resend() {
  gate();
  panel.setBrightness8(bri);
  uploadPending = true;
}

void applyGamma() {
  panel.buildGamma();
  if (rawGamma)
    for (int v = 0; v < 256; v++) panel._gamma[v] = (uint16_t)std::min<uint32_t>(P::GRAY_MAX, (uint32_t)v * rawMult);
}

// ---------------------------------------------------------------- registers
uint16_t regVal(int i, int c) { return i == 2 ? panel._reg2Normal[c] : panel._regs[i][c]; }
void regSet(int i, int c, uint16_t v) {
  if (i == 2) panel._reg2Normal[c] = v;
  else panel._regs[i][c] = v;
}
void regsChanged() {
  if (!initOn) Serial.println("note: init 0 - register changes reach the panel only after 'init 1'");
  panel.applyRange();          // copies register 2 in (and the low range, if dimauto is on)
  panel._regsDirty = true;
  resend();
}

int huntReg = -1, huntBit = 0;
uint16_t huntBase[3];

const char *bitNote(int reg, int bit) {
  if (reg == 1 && bit >= 8 && bit <= 12) return "  (scan lines: rows will garble)";
  if (reg == 2 && bit == 9) return "  (current range, datasheet cfg2[9])";
  if (reg == 2 && bit == 8) return "  (range bits 01/11; 00 was 'off')";
  if (reg == 2 && bit <= 7) return "  (current trim)";
  if (reg == 2 && bit == 14) return "  (must stay set: full-on fault)";
  if (reg == 2 && bit >= 10 && bit <= 13) return "  (no visible effect so far; STP1612: 11-12 PWM mode, 10 sync)";
  return "";
}

void huntApply() {
  for (int c = 0; c < 3; c++) regSet(huntReg, c, huntBase[c] ^ (1 << huntBit));
  Serial.printf("hunt reg%d bit %2d: %04X -> %04X%s\n", huntReg, huntBit, huntBase[0],
                (uint16_t)(huntBase[0] ^ (1 << huntBit)), bitNote(huntReg, huntBit));
  regsChanged();
}

// ---------------------------------------------------------------- clock
void setClock(int div, int bck) {
  clkDiv = constrain(div, 1, 255);
  bckDiv = constrain(bck, 1, 63);
  I2S1.clkm_conf.clkm_div_num = clkDiv;
  I2S1.sample_rate_conf.tx_bck_div_num = bckDiv;
}
float wordMHz() { return 80.0f / (clkDiv * bckDiv); }
float frameUs() { return panel.frameWords() / wordMHz(); }

void measureRate() {
  const uint32_t g0 = gTotal, t0 = micros();
  delay(1000);
  const uint32_t frames = gTotal - g0, dt = micros() - t0;
  const float fps = frames * 1e6f / dt;
  Serial.printf("rate: %.1f scan frames/s -> word clock %.2f MHz (set %.2f), GCLK %.2f MHz\n", fps,
                fps * panel.frameWords() / 1e6f, wordMHz(), fps * panel.frameWords() / 2e6f);
  Serial.printf("      PWM cycle of %u frames = %.1f ms (%.1f Hz)%s\n", (unsigned)cycleLen, cycleLen * 1000.0f / fps,
                fps / cycleLen, animFps ? "   [anim on: upload words not counted]" : "");
  if (wordMHz() > 25.0f) Serial.println("      note: CLK above the 25 MHz DCLK spec");
}

// ---------------------------------------------------------------- compare slots
struct Slot { bool used; uint8_t bri; uint16_t regs[5][3]; int div, bck, upl; };
Slot slots[2] = {};
uint32_t swapMs = 0, lastSwap = 0;
int swapNext = 0;

void saveSlot(int s) {
  Slot &o = slots[s];
  o.used = true; o.bri = bri; o.div = clkDiv; o.bck = bckDiv; o.upl = uplMode;
  for (int i = 0; i < 5; i++) for (int c = 0; c < 3; c++) o.regs[i][c] = regVal(i, c);
}
void loadSlot(int s) {
  const Slot &o = slots[s];
  if (!o.used) { Serial.printf("slot %d is empty\n", s + 1); return; }
  if (o.upl != uplMode) setUplMode(o.upl);
  waitIdle();
  setClock(o.div, o.bck);
  bri = o.bri;
  for (int i = 0; i < 5; i++) for (int c = 0; c < 3; c++) regSet(i, c, o.regs[i][c]);
  regsChanged();
}

// ---------------------------------------------------------------- status
void printStatus() {
  const char *pn[3] = {"dim ramps", "dim scene", "flat"};
  Serial.printf("pattern %d (%s)  flat %u,%u,%u  bri %u  floor %u  gamma %s",
                pattern, pn[pattern], flatC[0], flatC[1], flatC[2], bri, panel.getGrayFloor(), rawGamma ? "raw x" : "cie");
  if (rawGamma) Serial.print(rawMult);
  Serial.printf("  anim %d fps  dimauto %d%s  gb %d", animFps, panel.useDimRange, panel.dimRangeActive() ? " (low range active)" : "",
                panel.gainBrightness);
  if (panel.gainActive()) Serial.printf(" (gain %u)", panel.gainActive());
  Serial.println();
  for (int i = 0; i < 5; i++)
    Serial.printf("  reg%d  R %04X  G %04X  B %04X%s\n", i, panel.getRegister(i, 0), panel.getRegister(i, 1),
                  panel.getRegister(i, 2), (i == huntReg) ? "   <- hunting" : "");
  const uint16_t r2 = panel.getRegister(2, 1);
  Serial.printf("  reg2 (G chip): range bits %u%u, gain@bits0-7 %u, @1-8 %u, @2-9 %u\n", (r2 >> 9) & 1, (r2 >> 8) & 1,
                r2 & 0xFF, (r2 >> 1) & 0xFF, (r2 >> 2) & 0xFF);
  Serial.printf("  clock: div %d x bck %d = %.2f MHz word, GCLK %.2f MHz, frame %.1f us, cycle %u frames = %.1f ms\n",
                clkDiv, bckDiv, wordMHz(), wordMHz() / 2, frameUs(), (unsigned)cycleLen, cycleLen * frameUs() / 1000);
  Serial.printf("  upl %d  phase %u  vsyncOnUpdate %d  init %d  dbl %d  frames since VSYNC %u  VSYNCs %u\n", uplMode,
                (unsigned)phaseOff, panel.vsyncOnUpdate, initOn, panel.doubleUpload, (unsigned)sinceVs, (unsigned)vsyncCount);
  Serial.printf("  upload: %d slices x %d passes x %u frames = %u frames; last %lu us (build %lu us)%s\n",
                panel.uploadParts, panel.doubleUpload ? 2 : 1, (unsigned)sliceFrames,
                (unsigned)(panel.uploadParts * (panel.doubleUpload ? 2 : 1) * sliceFrames),
                (unsigned long)panel.lastUploadUs(), (unsigned long)panel.lastBuildUs(), panel.pipelined() ? " pipelined" : "");
}

void printHelp() {
  Serial.println(
      "image: pat 0|1|2  lvl v | lvl r g b  bri n  floor n  gamma cie | gamma raw [m]  only 0-3  anim fps  dimauto 0|1  gb 0|1\n"
      "exp1:  trim hex [g b]  range 0-3  gain 0-255  gainpos 0-2\n"
      "exp2:  clk MHz | clk div bck   rate\n"
      "exp3:  reg i hex [g b]  flip i bit  hunt i  n  p  hunt off  regs\n"
      "exp4:  upl 0-3  cycle n  phase n  vsync 0|1  init 0|1  dbl 0|1\n"
      "cmp:   save 1|2  load 1|2  swap sec    ?  help  reset");
}

// ---------------------------------------------------------------- serial commands
bool needDraw = true;

void command(String line) {
  line.trim();
  if (!line.length()) return;
  String tok[5];
  int nt = 0;
  for (int i = 0; i < (int)line.length() && nt < 5;) {
    while (i < (int)line.length() && (line[i] == ' ' || line[i] == ',')) i++;
    int j = i;
    while (j < (int)line.length() && line[j] != ' ' && line[j] != ',') j++;
    if (j > i) tok[nt++] = line.substring(i, j);
    i = j;
  }
  const String &cmd = tok[0];
  auto num = [&](int k) { return tok[k].toInt(); };
  auto hex = [&](int k) { return (uint16_t)strtoul(tok[k].c_str(), nullptr, 16); };
  // value list for registers: one value (all colours) or R G B
  auto rgbArgs = [&](int k, uint16_t out[3]) -> bool {
    if (nt == k + 1) { out[0] = out[1] = out[2] = hex(k); return true; }
    if (nt == k + 3) { for (int c = 0; c < 3; c++) out[c] = hex(k + c); return true; }
    Serial.println("give one hex value or three (R G B)");
    return false;
  };

  if (cmd == "?") {
  } else if (cmd == "help") { printHelp(); return;
  } else if (cmd == "reset") {
    Serial.println("restarting...");
    Serial.flush();
    delay(50);
    ESP.restart();
  } else if (cmd == "pat" && nt > 1) { pattern = constrain(num(1), 0, 2); needDraw = true;
  } else if (cmd == "lvl" && nt > 1) {
    for (int c = 0; c < 3; c++) flatC[c] = constrain(num(nt >= 4 ? 1 + c : 1), 0, 255);
    pattern = 2; needDraw = true;
  } else if (cmd == "bri" && nt > 1) { bri = constrain(num(1), 0, 255); resend();
  } else if (cmd == "floor" && nt > 1) { panel.setGrayFloor(constrain(num(1), 0, 4095)); applyGamma(); resend();
  } else if (cmd == "gamma" && nt > 1) {
    rawGamma = tok[1] == "raw";
    if (rawGamma && nt > 2) rawMult = constrain(num(2), 1, 2048);
    applyGamma(); resend();
  } else if (cmd == "only" && nt > 1) { onlyTile = constrain(num(1), 0, PANELS_HIGH); needDraw = true;
  } else if (cmd == "anim" && nt > 1) { animFps = constrain(num(1), 0, 60); needDraw = true;
  } else if (cmd == "gb" && nt > 1) { panel.gainBrightness = num(1) != 0; panel.setBrightness(bri); regsChanged();
  } else if (cmd == "dimauto" && nt > 1) { panel.useDimRange = num(1) != 0; panel.setBrightness(bri); regsChanged();

  } else if (cmd == "trim" && nt > 1) {
    uint16_t v[3];
    if (!rgbArgs(1, v)) return;
    for (int c = 0; c < 3; c++) regSet(2, c, (regVal(2, c) & 0xFF00) | (v[c] & 0xFF));
    regsChanged();
  } else if (cmd == "range" && nt > 1) {
    const uint16_t r = num(1) & 3;
    for (int c = 0; c < 3; c++) regSet(2, c, (regVal(2, c) & ~0x0300) | (r << 8));
    regsChanged();
  } else if (cmd == "gain" && nt > 1) {
    const uint16_t g = constrain(num(1), 0, 255), m = 0xFF << gainPos;
    for (int c = 0; c < 3; c++) regSet(2, c, (regVal(2, c) & ~m) | (g << gainPos));
    regsChanged();
  } else if (cmd == "gainpos" && nt > 1) { gainPos = constrain(num(1), 0, 2);

  } else if (cmd == "clk" && nt > 1) {
    if (nt > 2) setClock(num(1), num(2));
    else switch (num(1)) {
      case 5: setClock(8, 2); break;
      case 10: setClock(4, 2); break;
      case 13: setClock(3, 2); break;
      case 20: setClock(2, 2); break;
      case 40: setClock(2, 1); break;
      default: Serial.println("clk 5|10|13|20|40, or clk <div> <bck>"); return;
    }
    if (wordMHz() > 25.0f) Serial.println("warning: CLK (DCLK) above the datasheet's 25 MHz");
    Serial.println("check with 'rate' (anim 0) that the clock really changed");
  } else if (cmd == "rate") { measureRate(); return;

  } else if (cmd == "reg" && nt > 2) {
    const int i = num(1);
    uint16_t v[3];
    if (i < 0 || i > 4 || !rgbArgs(2, v)) return;
    for (int c = 0; c < 3; c++) regSet(i, c, v[c]);
    regsChanged();
  } else if (cmd == "flip" && nt > 2) {
    const int i = num(1), b = num(2);
    if (i < 0 || i > 4 || b < 0 || b > 15) return;
    for (int c = 0; c < 3; c++) regSet(i, c, regVal(i, c) ^ (1 << b));
    Serial.printf("reg%d bit %d toggled%s\n", i, b, bitNote(i, b));
    regsChanged();
  } else if (cmd == "hunt" && nt > 1) {
    if (huntReg >= 0) for (int c = 0; c < 3; c++) regSet(huntReg, c, huntBase[c]);
    if (tok[1] == "off") { huntReg = -1; regsChanged();
    } else {
      huntReg = constrain(num(1), 0, 4);
      huntBit = 0;
      for (int c = 0; c < 3; c++) huntBase[c] = regVal(huntReg, c);
      huntApply();
    }
    return;
  } else if ((cmd == "n" || cmd == "p") && huntReg >= 0) {
    huntBit = (huntBit + (cmd == "n" ? 1 : 15)) & 15;
    huntApply();
    return;
  } else if (cmd == "regs") {
    huntReg = -1;
    for (int i = 0; i < 5; i++) for (int c = 0; c < 3; c++) regSet(i, c, i == 2 ? defReg2[c] : defRegs[i][c]);
    regsChanged();

  } else if (cmd == "upl" && nt > 1) { setUplMode(constrain(num(1), 0, 3)); needDraw = true;
  } else if (cmd == "cycle" && nt > 1) { cycleLen = constrain(num(1), 1, 4096);
  } else if (cmd == "phase" && nt > 1) { phaseOff = constrain(num(1), 0, 4095);
  } else if (cmd == "init" && nt > 1) { setInit(num(1) != 0); needDraw = true;
  } else if (cmd == "dbl" && nt > 1) { waitIdle(); panel.doubleUpload = num(1) != 0; needDraw = true;
  } else if (cmd == "vsync" && nt > 1) { waitIdle(); panel.setVsyncOnUpdate(num(1) != 0); uploadPending = true;

  } else if (cmd == "save" && nt > 1) { saveSlot(constrain(num(1), 1, 2) - 1);
  } else if (cmd == "load" && nt > 1) { swapMs = 0; loadSlot(constrain(num(1), 1, 2) - 1);
  } else if (cmd == "swap" && nt > 1) {
    swapMs = constrain(num(1), 0, 600) * 1000UL;
    if (swapMs && (!slots[0].used || !slots[1].used)) { Serial.println("save 1 and save 2 first"); swapMs = 0; }
    lastSwap = millis() - swapMs;
    swapNext = 0;
    return;
  } else {
    printHelp();
    return;
  }
  printStatus();
}

void handleSerial() {
  static String line;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n' || c == '\r') { command(line); line = ""; }
    else if (line.length() < 80) line += c;
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);
  delay(200);
  panel.useDimRange = false;   // brightness experiments pick the range by hand
  for (int i = 0; i < PANELS_HIGH; i++) panel.setPanelPlace(i, 0, START_TILE[i], START_ROTATED[i]);
  Serial.println("\nFlickerLab: starting panel...");
  if (!panel.begin()) {
    Serial.println("panel.begin() failed");
    while (true) delay(1000);
  }
  Serial.printf("panel running: DMA at %08lX, free heap %u\n", (unsigned long)panel.dmaPosition(),
                (unsigned)ESP.getFreeHeap());
  for (int i = 0; i < 5; i++) for (int c = 0; c < 3; c++) defRegs[i][c] = panel._regs[i][c];
  for (int c = 0; c < 3; c++) defReg2[c] = panel._reg2Normal[c];

  // Start-up check, before anything experimental: a clearly visible frame for 2 seconds
  panel.setBrightness(bri);
  panel.fillScreen(0);
  panel.drawRect(0, 0, panel.width(), panel.height(), rgb(255, 0, 0));
  panel.fillRect(2, 2, 30, 20, rgb(255, 255, 255));
  panel.fillRect(34, 2, 30, 20, rgb(0, 255, 0));
  panel.fillRect(66, 2, 28, 20, rgb(0, 0, 255));
  panel.show();
  Serial.printf("start-up image sent (upload %lu us): red border, white/green/blue blocks\n",
                (unsigned long)panel.lastUploadUs());
  delay(2000);

#if FRAME_COUNTER
  if (installCounter()) Serial.println("frame counter installed");
  else Serial.println("frame counter: no memory / interrupt (exp 4 unavailable)");
#else
  Serial.println("frame counter disabled (FRAME_COUNTER 0): upl 2/3 and rate unavailable");
#endif
  saveSlot(0);
  saveSlot(1);
  drawPattern(0);
  panel.show();                // upl 0: ends with VSYNC, which zeroes the frame count
  needDraw = false;
  Serial.println("FlickerLab ready. 'help' for commands.");
  printStatus();
}

void loop() {
  static int frame = 0;
  static uint32_t lastAnim = 0;
  handleSerial();
  pollUpload();

  if (needDraw || (animFps > 0 && millis() - lastAnim >= 1000UL / animFps)) {
    lastAnim = millis();
    needDraw = false;
    sendFrame(frame++);
  }

  // Safety: a runaway interrupt would starve everything; switch it off if it fires far
  // more often than frames can (about 6000/s at 40 MHz).
  static uint32_t lastCheck = 0, lastCalls = 0;
  if (millis() - lastCheck >= 1000) {
    lastCheck = millis();
    if (isrCalls - lastCalls > 50000) {
      I2S1.int_ena.val = 0;
      Serial.println("frame counter interrupt ran away: disabled");
    }
    lastCalls = isrCalls;
  }

  if (swapMs && millis() - lastSwap >= swapMs) {
    lastSwap = millis();
    loadSlot(swapNext);
    Serial.printf("swap: slot %d\n", swapNext + 1);
    swapNext ^= 1;
  }
  delay(1);
}
