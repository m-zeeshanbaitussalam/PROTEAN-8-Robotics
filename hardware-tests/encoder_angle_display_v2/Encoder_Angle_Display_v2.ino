/*
  EC12 ENCODER ANGLE  ->  3 x 7-SEGMENT DISPLAY   (v2, with test mode)   Board: Arduino UNO
  Combines your encoder board (27k + 100nF per channel) with the 3-digit display.

  The display shows the knob angle 0-359 degrees (like a compass).
  Serial Monitor: set the baud box (bottom right) to 115200, or you get garbage.
  It shows direction, degrees moved, total degrees and counts.

  SERIAL COMMANDS (type the letter, press Enter)
    r = reset to 0 degrees
    s = signal trace on/off: prints the A and B switch states at every change
        (turn slowly) - this is the encoder INPUT
    d = display mode: angle  <->  A/B test view (left digit = A, right digit = B)
    v = live voltage view on/off
  RESET BUTTON (A2)
    short press = reset to 0      hold 1 second = switch display mode (same as d)

  ENCODER CHECK (what correct looks like)
    At rest on a click both switches are open: A=1 B=1.
    One click one way      : 11 -> 10 -> 00 -> 01 -> 11   = 4 counts = +15 deg
    One click the other way: 11 -> 01 -> 00 -> 10 -> 11   = 4 counts = -15 deg
    If at rest you sometimes see 00 instead of 11, you have a 12-pulse encoder:
    set PULSES_PER_REV = 12 and COUNTS_PER_CLICK = 2.
    One full turn (24 clicks) = 96 counts = 360 deg, display back to 0.

  ------------------------------ WIRING ------------------------------
  ENCODER BOARD (no changes to the board)
    A  (pin side of the 27k, where the 100nF is)  -> A0
    B  (pin side of the 27k, where the 100nF is)  -> A1
    GND                                           -> GND   (encoder middle pin C = GND)
  RESET BUTTON
    A2 -> button -> GND        (sets the angle back to 0)
  DISPLAY (same as the counter project)
    D2..D8 = segments a..g  (220 ohm each, shared by all 3 displays)
    D9 / D10 / D11 = hundreds / tens / ones digit  (1k -> BC547 transistor)
  LEDS
    D12 = direction LED (optional, 330 ohm to GND): ON = clockwise, OFF = counter-clockwise
    D13 = on-board L LED: flashes on every encoder step
  D0 and D1 stay empty for USB uploading.

  ------------------------- WHY ANALOG READING -------------------------
  The 27k series resistor and the UNO's internal pull-up (20-50k) form a voltage
  divider. When an encoder switch closes, the pin only drops to about 1.8-2.9 V,
  which digitalRead() cannot reliably see as LOW. So A0/A1 are read as voltages
  with a software Schmitt trigger: below 3.4 V = LOW, above 4.0 V = HIGH.
*/

// ============================ SETTINGS ============================
// Display type - same table as the counter project:
//   Common cathode + NPN transistors (BC547/2N2222): SEG_ON HIGH, DIGIT_ON HIGH   <- default
//   Common cathode, no transistors:                  SEG_ON HIGH, DIGIT_ON LOW
//   Common anode  + PNP transistors (BC557/2N3906):  SEG_ON LOW,  DIGIT_ON LOW
//   Common anode,  no transistors:                   SEG_ON LOW,  DIGIT_ON HIGH
const uint8_t SEG_ON   = HIGH;
const uint8_t DIGIT_ON = HIGH;

// Encoder - check with one full turn (type r, turn exactly once, read "counts"):
//   about 96 counts -> PULSES_PER_REV = 24      about 48 counts -> PULSES_PER_REV = 12
const int  PULSES_PER_REV    = 24;
// COUNTS_PER_CLICK = counts in one full turn / clicks you feel in one full turn
//   (96 counts and 24 clicks -> 4,   48 counts and 24 clicks -> 2)
const int  COUNTS_PER_CLICK  = 4;
const bool SHOW_WHOLE_CLICKS = true;    // true : angle moves in whole clicks (15 deg), no flicker
                                        // false: angle moves every quarter step (3.75 deg)
const bool REVERSE_DIRECTION = false;   // set true if clockwise shows as CCW

// Voltage thresholds with hysteresis (millivolts)
const int LOW_BELOW_MV  = 3400;         // becomes LOW when the voltage drops below this
const int HIGH_ABOVE_MV = 4000;         // becomes HIGH when the voltage rises above this

const bool     SHOW_LEADING_ZEROS = false;  // false shows " 15", true shows "015"
const uint8_t  DEBOUNCE_MS  = 20;           // reset button
const uint16_t LONG_PRESS_MS = 1000;        // hold the reset button this long = change display mode
const uint16_t DIGIT_US     = 2000;         // how long each digit stays lit (microseconds)
const uint16_t STEP_LED_MS  = 30;           // L LED flash length per step
// ==================================================================

// ------------------------------ PINS ------------------------------
const uint8_t PIN_ENC_A    = A0;
const uint8_t PIN_ENC_B    = A1;
const uint8_t PIN_RESET    = A2;
const uint8_t PIN_DIR_LED  = 12;
const uint8_t PIN_STEP_LED = 13;
const uint8_t SEG_PINS[7]   = {2, 3, 4, 5, 6, 7, 8};  // a b c d e f g
const uint8_t DIGIT_PINS[3] = {9, 10, 11};            // hundreds, tens, ones

// ------------------------------ TYPES -----------------------------
struct Button {
  uint8_t pin;
  bool stable;                 // true = pressed (after debounce)
  bool lastReading;
  unsigned long lastChange;
};

// ----------------------------- CONSTANTS --------------------------
const long  COUNTS_PER_REV = PULSES_PER_REV * 4L;
const float DEG_PER_COUNT  = 360.0 / COUNTS_PER_REV;
const float DEG_PER_CLICK  = DEG_PER_COUNT * COUNTS_PER_CLICK;

// state = (A << 1) | B,  index = (oldState << 2) | newState
const int8_t QUAD_TABLE[16] = {
   0, +1, -1,  0,
  -1,  0,  0, +1,
  +1,  0,  0, -1,
   0, -1, +1,  0
};

// Segment patterns for 0-9   (bit0 = a ... bit6 = g)
const uint8_t DIGIT_FONT[10] = {
  0b0111111, 0b0000110, 0b1011011, 0b1001111, 0b1100110,
  0b1101101, 0b1111101, 0b0000111, 0b1111111, 0b1101111
};
const uint8_t BLANK = 0;

// ----------------------------- GLOBALS ----------------------------
long    rawCount  = 0;         // every switch change (+1 / -1)
long    clicks    = 0;         // whole clicks, with hysteresis (no flicker at rest)
uint8_t lastState = 3;
bool    levelA = true, levelB = true;

int  shownAngle = -1;
long lastShownCount = 0;
unsigned long lastPrintMs = 0;

bool voltView  = false;
bool traceView = false;        // print every A/B change
bool abMode    = false;        // false = display shows angle, true = display shows A and B
unsigned long pressStart = 0;
unsigned long lastVoltMs = 0;
int minA = 9999, maxA = 0, minB = 9999, maxB = 0;

unsigned long stepLedStart = 0;
bool stepLedOn = false;

Button btnReset = {PIN_RESET, false, false, 0};

uint8_t digitPattern[3] = {BLANK, BLANK, BLANK};
uint8_t currentDigit = 0;
unsigned long lastScan = 0;


// ======================= 1. ENCODER (analog) =======================
int readMv(uint8_t pin) {                      // pull-up stays on during analogRead on the UNO
  return (long)analogRead(pin) * 5000L / 1023;
}

bool updateLevel(bool level, int mv) {         // software Schmitt trigger
  if (level && mv < LOW_BELOW_MV)   return false;
  if (!level && mv > HIGH_ABOVE_MV) return true;
  return level;
}

long getCount() {
  return REVERSE_DIRECTION ? -rawCount : rawCount;
}

// Whole clicks change only when the count reaches the next click position,
// so a knob resting on a switch edge does not flicker between two values.
void updateClicks(long count) {
  while (count >= (clicks + 1) * COUNTS_PER_CLICK) clicks++;
  while (count <= (clicks - 1) * COUNTS_PER_CLICK) clicks--;
}

float totalDegrees() {
  return SHOW_WHOLE_CLICKS ? clicks * DEG_PER_CLICK : getCount() * DEG_PER_COUNT;
}

int angle0to359(float deg) {
  long a = lround(deg) % 360;
  if (a < 0) a += 360;
  return (int)a;
}


// ======================= 2. RESET BUTTON =======================
bool longDone = false;

void initButton(Button &b) {
  pinMode(b.pin, INPUT_PULLUP);
  b.stable      = (digitalRead(b.pin) == LOW);
  b.lastReading = b.stable;
  b.lastChange  = millis();
  longDone      = b.stable;                    // held at power-up: ignore until released
}

// 0 = nothing, 1 = short press (reported on release), 2 = long press (after LONG_PRESS_MS)
uint8_t buttonEvent(Button &b) {
  bool reading = (digitalRead(b.pin) == LOW);
  if (reading != b.lastReading) {
    b.lastReading = reading;
    b.lastChange  = millis();
  }
  if (reading != b.stable && (millis() - b.lastChange) >= DEBOUNCE_MS) {
    b.stable = reading;
    if (b.stable) {                            // just pressed
      pressStart = millis();
      longDone   = false;
    } else if (!longDone) {                    // released before the long-press time
      return 1;
    }
  }
  if (b.stable && !longDone && (millis() - pressStart) >= LONG_PRESS_MS) {
    longDone = true;
    return 2;
  }
  return 0;
}

void resetAngle() {
  rawCount = 0;
  clicks = 0;
  lastShownCount = 0;
  Serial.println(F("Reset -> 0 deg.  Test: turn exactly ONE full turn - counts should be 96, display back to 0."));
}


// ======================= 3. DISPLAY =======================
void displaySet(int value) {
  uint8_t h = value / 100;
  uint8_t t = (value / 10) % 10;
  uint8_t o = value % 10;
  digitPattern[0] = DIGIT_FONT[h];
  digitPattern[1] = DIGIT_FONT[t];
  digitPattern[2] = DIGIT_FONT[o];
  if (!SHOW_LEADING_ZEROS && h == 0) {
    digitPattern[0] = BLANK;
    if (t == 0) digitPattern[1] = BLANK;
  }
}

// Test view: left digit = switch A, right digit = switch B (1 = open, 0 = closed)
void displayAB() {
  digitPattern[0] = DIGIT_FONT[levelA ? 1 : 0];
  digitPattern[1] = BLANK;
  digitPattern[2] = DIGIT_FONT[levelB ? 1 : 0];
}

void displayOff() {
  for (uint8_t i = 0; i < 3; i++) digitalWrite(DIGIT_PINS[i], !DIGIT_ON);
}

void displayScan() {                           // one digit at a time, very fast
  if (micros() - lastScan < DIGIT_US) return;
  lastScan = micros();
  displayOff();
  currentDigit = (currentDigit + 1) % 3;
  uint8_t pattern = digitPattern[currentDigit];
  for (uint8_t s = 0; s < 7; s++) {
    digitalWrite(SEG_PINS[s], (pattern & (1 << s)) ? SEG_ON : !SEG_ON);
  }
  digitalWrite(DIGIT_PINS[currentDigit], DIGIT_ON);
}


// ======================= 4. SERIAL OUTPUT =======================
void printSigned(float v, uint8_t decimals) {
  if (v >= 0) Serial.print('+');
  Serial.print(v, decimals);
}

void printMotion(long count) {
  long  moved    = count - lastShownCount;
  float totalDeg = totalDegrees();
  Serial.print(moved > 0 ? F("CW  | moved ") : F("CCW | moved "));
  printSigned(moved * DEG_PER_COUNT, 2);
  Serial.print(F(" deg | total "));
  printSigned(totalDeg, 2);
  Serial.print(F(" deg | display "));
  Serial.print(angle0to359(totalDeg));
  Serial.print(F(" | counts "));
  Serial.print(count);
  Serial.print(F(" | clicks "));
  Serial.println(clicks);
}

// One line per A/B change: the encoder INPUT and what the code makes of it
void printTrace(int a, int b, int8_t step) {
  Serial.print(F("A="));   Serial.print(levelA ? 1 : 0);
  Serial.print(F(" B="));  Serial.print(levelB ? 1 : 0);
  Serial.print(F("  ("));  Serial.print(a / 1000.0, 2);
  Serial.print(F(" V / ")); Serial.print(b / 1000.0, 2);
  Serial.print(F(" V)  "));
  if (step == 0) {
    Serial.print(F("SKIPPED - both changed at once (turned too fast)"));
  } else {
    Serial.print(F("step ")); Serial.print(step > 0 ? F("+1") : F("-1"));
  }
  Serial.print(F("  counts ")); Serial.print(getCount());
  Serial.print(F("  clicks "));  Serial.print(clicks);
  Serial.print(F("  angle "));   Serial.println(angle0to359(totalDegrees()));
}

void printVolts(int a, int b) {
  Serial.print(F("A: "));   Serial.print(a / 1000.0, 2);
  Serial.print(F(" V (min "));  Serial.print(minA / 1000.0, 2);
  Serial.print(F(" / max "));   Serial.print(maxA / 1000.0, 2);
  Serial.print(F(")  |  B: ")); Serial.print(b / 1000.0, 2);
  Serial.print(F(" V (min "));  Serial.print(minB / 1000.0, 2);
  Serial.print(F(" / max "));   Serial.print(maxB / 1000.0, 2);
  Serial.println(F(")"));
}


// ======================= MAIN =======================
void setup() {
  for (uint8_t i = 0; i < 7; i++) {
    pinMode(SEG_PINS[i], OUTPUT);
    digitalWrite(SEG_PINS[i], !SEG_ON);
  }
  for (uint8_t i = 0; i < 3; i++) pinMode(DIGIT_PINS[i], OUTPUT);
  displayOff();

  pinMode(PIN_DIR_LED, OUTPUT);
  digitalWrite(PIN_DIR_LED, LOW);
  pinMode(PIN_STEP_LED, OUTPUT);
  digitalWrite(PIN_STEP_LED, LOW);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  initButton(btnReset);

  Serial.begin(115200);
  delay(100);                                  // let the 100nF capacitors charge

  int a = readMv(PIN_ENC_A);
  int b = readMv(PIN_ENC_B);
  levelA = a > (LOW_BELOW_MV + HIGH_ABOVE_MV) / 2;
  levelB = b > (LOW_BELOW_MV + HIGH_ABOVE_MV) / 2;
  lastState = (levelA << 1) | levelB;

  shownAngle = 0;
  displaySet(0);

  Serial.println();
  Serial.println(F("===== EC12 Encoder -> 7-segment (UNO, analog) ====="));
  Serial.print(F("Pulses/rev "));      Serial.print(PULSES_PER_REV);
  Serial.print(F(" | counts/rev "));   Serial.print(COUNTS_PER_REV);
  Serial.print(F(" | "));              Serial.print(DEG_PER_COUNT, 2);
  Serial.print(F(" deg per count | ")); Serial.print(DEG_PER_CLICK, 2);
  Serial.println(F(" deg per click"));
  Serial.print(F("Start voltage: A="));  Serial.print(a / 1000.0, 2);
  Serial.print(F(" V  B="));             Serial.print(b / 1000.0, 2);
  Serial.println(F(" V  (open switch ~5 V, closed ~2-3 V)"));
  Serial.println(F("Commands: r = reset   s = signal trace   d = display A/B test view   v = voltages"));
  Serial.println(F("Correct encoder: at rest A=1 B=1, one click = 11 -> 10 -> 00 -> 01 -> 11 = 4 counts = 15 deg"));
  Serial.println();
}

void toggleDisplayMode() {
  abMode = !abMode;
  if (abMode) {
    displayAB();
    Serial.println(F("Display: A/B test view (left = A, right = B, 1 = open, 0 = closed)"));
  } else {
    shownAngle = -1;                           // forces the angle to be redrawn
    Serial.println(F("Display: angle"));
  }
}

void loop() {
  displayScan();

  // ---- 1. read the encoder and decode ----
  int a = readMv(PIN_ENC_A);
  int b = readMv(PIN_ENC_B);
  if (a < minA) minA = a;
  if (a > maxA) maxA = a;
  if (b < minB) minB = b;
  if (b > maxB) maxB = b;

  levelA = updateLevel(levelA, a);
  levelB = updateLevel(levelB, b);
  uint8_t state = (levelA << 1) | levelB;
  if (state != lastState) {
    int8_t step = QUAD_TABLE[(lastState << 2) | state];
    rawCount += step;
    lastState = state;
    if (step != 0) {
      if (REVERSE_DIRECTION) step = -step;
      digitalWrite(PIN_DIR_LED, step > 0 ? HIGH : LOW);   // direction LED
      digitalWrite(PIN_STEP_LED, HIGH);                   // L LED flash
      stepLedStart = millis();
      stepLedOn = true;
    }
    updateClicks(getCount());
    if (traceView) printTrace(a, b, step);                // encoder input, line by line
    if (abMode) displayAB();
  }
  if (stepLedOn && millis() - stepLedStart >= STEP_LED_MS) {
    digitalWrite(PIN_STEP_LED, LOW);
    stepLedOn = false;
  }

  // ---- 2. update the display ----
  long count = getCount();
  updateClicks(count);
  int angle = angle0to359(totalDegrees());
  if (!abMode && angle != shownAngle) {
    shownAngle = angle;
    displaySet(angle);
  }

  // ---- 3. reset button + serial commands ----
  uint8_t ev = buttonEvent(btnReset);
  if (ev == 1) resetAngle();
  if (ev == 2) toggleDisplayMode();
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      resetAngle();
    } else if (c == 'd' || c == 'D') {
      toggleDisplayMode();
    } else if (c == 's' || c == 'S') {
      traceView = !traceView;
      Serial.println(traceView ? F("Signal trace ON - turn the knob SLOWLY, one click at a time")
                               : F("Signal trace OFF"));
    } else if (c == 'v' || c == 'V') {
      voltView = !voltView;
      minA = minB = 9999;
      maxA = maxB = 0;
      Serial.println(voltView ? F("Voltage view ON - turn the knob slowly")
                              : F("Voltage view OFF"));
    }
  }

  // ---- 4. print the motion (at most every 50 ms) ----
  count = getCount();
  if (traceView) lastShownCount = count;       // trace already prints every change
  if (count != lastShownCount && millis() - lastPrintMs >= 50) {
    printMotion(count);
    lastShownCount = count;
    lastPrintMs = millis();
  }

  // ---- 5. live voltage view ----
  if (voltView && millis() - lastVoltMs >= 250) {
    printVolts(a, b);
    minA = minB = 9999;
    maxA = maxB = 0;
    lastVoltMs = millis();
  }
}
