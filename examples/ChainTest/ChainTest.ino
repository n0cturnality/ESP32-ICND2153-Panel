/*
  ESP32-ICND2153-Panel - ChainTest

  Checks two (or more) chained panels. Wire the ESP32 to panel 1's input, then a
  HUB75 ribbon from panel 1's output to panel 2's input. Panel 1 is the one the
  ESP32 is plugged into.

  The test screen numbers the canvas tiles 1, 2, ... left to right, then top to
  bottom, each with a border and an arrow pointing up. Chain panel 1 is the one the
  ESP32 is plugged into, panel 2 the next along the ribbons, and so on.
  If a panel shows the wrong number, tell the sketch which tile that chain panel
  really is with p<panel>=<tile>. If its arrow points down, send r<panel>.
  Then copy the setPanelPlace() lines it prints into your own sketch.

  Serial Monitor at 115200 baud, line ending "Newline":
    t0      panel numbers, borders and up arrows (default)
    t1      a bar sweeping across the whole canvas (should cross the seam smoothly)
    t2      colour bars and a grey ramp across the whole canvas
    t3      full white (for checking the power supply; keep it short)
    p<i>=<t> chain panel i sits at tile t, e.g. p3=1 (the panel at tile t moves to
             panel i's old tile)
    s       reverse the whole chain order
    r<i>    turn chain panel i by 180 degrees, e.g. r2
    b<n>    brightness 0-255, capped at MAX_BRIGHTNESS below
    f<n>    minimum level for lit LEDs, 0-4095 (0 = off, the default)
    ?       show the current layout

  Set the arrangement with PANELS_WIDE and PANELS_HIGH below: 3 x 1 = three in
  a row, 1 x 3 = a column of three, 2 x 2 = a square of four, 2 x 1 = two side by side.
*/
#include <ICND2153PanelDMA.h>

#define PANELS_WIDE 1
#define PANELS_HIGH 3

// Starting layout: where each chain panel sits (tile 0 = top) and whether it's upside
// down. This one is a column of three wired from the bottom up with short ribbons:
// panel 1 (ESP32) at the bottom, panel 2 in the middle turned 180 degrees, panel 3 on top.
const uint8_t START_TILE[] = {2, 1, 0};
const bool START_ROTATED[] = {false, true, false};

// Brightness cap for a small power supply. Current rises in step with brightness: one
// panel draws about 0.72 A at full white and full brightness, so at 100 three panels
// draw about 3 x 0.72 x 100/255 = 0.85 A even on the full-white screen. Set 255 to remove.
#define MAX_BRIGHTNESS 100
const int N = PANELS_WIDE * PANELS_HIGH;

ICND2153PanelDMA panel(ICND2153_DEFAULT_PINS, PANELS_WIDE, PANELS_HIGH);

int test = 0;
uint8_t brightness = 64;
int tileOf[ICND2153PanelDMA::MAX_PANELS];   // canvas tile (0-based) of each chain panel
bool rotated[ICND2153PanelDMA::MAX_PANELS] = {};

uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return panel.color565(r, g, b); }

// Where each chain panel (0 = the one the ESP32 is plugged into) sits on the canvas
void applyLayout() {
  for (int i = 0; i < N; i++) panel.setPanelPlace(i, tileOf[i] % PANELS_WIDE, tileOf[i] / PANELS_WIDE, rotated[i]);
}

void printLayout() {
  Serial.printf("%d panels, canvas %d x %d, brightness %d\n", N, panel.width(), panel.height(), brightness);
  for (int i = 0; i < N; i++)
    Serial.printf("  chain panel %d -> tile %d%s\n", i + 1, tileOf[i] + 1, rotated[i] ? ", rotated 180" : "");
  Serial.println("Code for your sketch:");
  for (int i = 0; i < N; i++)
    Serial.printf("  panel.setPanelPlace(%d, %d, %d, %s);\n", i, tileOf[i] % PANELS_WIDE, tileOf[i] / PANELS_WIDE,
                  rotated[i] ? "true" : "false");
}

// Numbers the canvas tiles 1, 2, ... left to right (then top to bottom). When the layout
// is right, the panels show 1, 2, ... in the same order you see them, arrows pointing up.
void drawNumbers() {
  const uint16_t cols[4] = {rgb(255, 60, 0), rgb(0, 200, 255), rgb(120, 255, 0), rgb(255, 0, 200)};
  panel.fillScreen(0);
  for (int t = 0; t < N; t++) {
    const int x0 = (t % PANELS_WIDE) * ICND2153PanelDMA::PANEL_W;
    const int y0 = (t / PANELS_WIDE) * ICND2153PanelDMA::PANEL_H;
    const uint16_t c = cols[t % 4];
    panel.drawRect(x0, y0, 96, 48, c);
    panel.setTextSize(4);
    panel.setTextColor(c);
    panel.setCursor(x0 + 12, y0 + 10);
    panel.print(t + 1);
    // arrow pointing up, on the right
    const int ax = x0 + 70;
    panel.fillTriangle(ax, y0 + 6, ax - 9, y0 + 18, ax + 9, y0 + 18, rgb(255, 255, 255));
    panel.fillRect(ax - 3, y0 + 18, 7, 22, rgb(255, 255, 255));
    // a dot marks the top-left corner of each tile
    panel.fillRect(x0 + 2, y0 + 2, 3, 3, rgb(255, 255, 0));
  }
}

void drawSweep(int frame) {
  panel.fillScreen(0);
  const int W = panel.width(), H = panel.height();
  const int x = frame % W;
  panel.fillRect(x, 0, 4, H, rgb(255, 120, 0));
  const int y = frame % H;
  panel.drawFastHLine(0, y, W, rgb(0, 120, 255));
}

void drawBars() {
  const uint16_t bars[8] = {rgb(255, 0, 0),   rgb(0, 255, 0),   rgb(0, 0, 255),     rgb(255, 255, 0),
                            rgb(0, 255, 255), rgb(255, 0, 255), rgb(255, 255, 255), rgb(255, 128, 0)};
  const int W = panel.width(), H = panel.height();
  panel.fillScreen(0);
  for (int i = 0; i < 8; i++) panel.fillRect(i * W / 8, 0, W / 8 + 1, H / 2, bars[i]);
  for (int x = 0; x < W; x++) {
    const uint8_t v = x * 255 / (W - 1);
    panel.drawFastVLine(x, H / 2, H - H / 2, rgb(v, v, v));
  }
}

void redraw(int frame) {
  switch (test) {
    case 1: drawSweep(frame); break;
    case 2: drawBars(); break;
    case 3: panel.fillScreen(rgb(255, 255, 255)); break;
    default: drawNumbers(); break;
  }
  panel.flipDMABuffer();
}

void handle(String s) {
  s.trim();
  if (!s.length()) return;
  const char c = s[0];
  const int v = s.substring(1).toInt();
  if (c == 't') test = constrain(v, 0, 3);
  else if (c == 's') { for (int i = 0; i < N / 2; i++) { int t = tileOf[i]; tileOf[i] = tileOf[N - 1 - i]; tileOf[N - 1 - i] = t; } applyLayout(); }
  else if (c == 'p' && v >= 1 && v <= N && s.indexOf('=') > 0) {
    const int t = s.substring(s.indexOf('=') + 1).toInt() - 1;
    if (t < 0 || t >= N) { Serial.println("no such tile"); return; }
    for (int j = 0; j < N; j++) if (tileOf[j] == t) tileOf[j] = tileOf[v - 1];   // swap with whoever had it
    tileOf[v - 1] = t;
    applyLayout();
  }
  else if (c == 'r' && v >= 1 && v <= N) { rotated[v - 1] = !rotated[v - 1]; applyLayout(); }
  else if (c == 'f') { panel.setGrayFloor(constrain(v, 0, 4095)); Serial.printf("floor %u\n", panel.getGrayFloor()); }
  else if (c == 'b') { brightness = constrain(v, 0, MAX_BRIGHTNESS); panel.setBrightness(brightness); }
  else if (c != '?') { Serial.println("unknown command"); return; }
  printLayout();
  redraw(0);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  if (!panel.begin()) {
    Serial.println("panel.begin() failed - see the messages above");
    while (true) delay(1000);
  }
  panel.setBrightness(brightness);
  for (int i = 0; i < N; i++) {
    tileOf[i] = (i < (int)sizeof(START_TILE)) ? START_TILE[i] : i;
    rotated[i] = (i < (int)sizeof(START_ROTATED)) ? START_ROTATED[i] : false;
  }
  applyLayout();
  Serial.printf("ChainTest: %d upload slices, free heap %u bytes\n", panel.uploadParts, ESP.getFreeHeap());
  printLayout();
  redraw(0);
}

void loop() {
  static String line;
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\n') { handle(line); line = ""; }
    else line += ch;
  }
  static uint32_t last = 0;
  static int frame = 0;
  if (test == 1 && millis() - last >= 30) {
    last = millis();
    redraw(++frame);
  }
}
