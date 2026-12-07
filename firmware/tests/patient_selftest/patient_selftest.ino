// =============================================================================
// patient_selftest.ino - Interactive hardware self-test of the PATIENT UNIT
// G3 Smart Pill Box - COM0454 Embedded Systems
//
// Use it while wiring the real box, before the demo.
// Open the Serial Monitor at 115200 baud (any line ending) and type one
// character, for example "1" for the button test. "h" shows the menu again.
//
// The sketch always answers "PING <n>" lines on the link with "PONG <n>",
// so the station board can run its own link test at the same time.
// =============================================================================
#include <Servo.h>
#include <SoftwareSerial.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ---------------------------------------------------------------------------
// Pins - must match firmware/patient_unit/config.h
// ---------------------------------------------------------------------------
const uint8_t FINGER_BTN_PIN = 2;               // button to GND, pressed = LOW
const uint8_t SPO2_BTN_PIN   = 4;               // button to GND, pressed = LOW
const uint8_t SERVO_PINS[3]  = {3, 5, 6};       // morning, noon, evening (SG90)
const uint8_t LED_PINS[3]    = {7, 8, 11};      // compartment LEDs, active HIGH
const uint8_t BUZZER_PIN     = 12;              // active buzzer
const uint8_t STATUS_LED_PIN = 13;              // on-board LED
const uint8_t LDR_PINS[3]    = {A0, A1, A2};    // 5V - LDR - pin - 10k - GND
const uint8_t PULSE_POT_PIN  = A3;              // potentiometer = heart rate
const uint8_t LINK_RX_PIN    = 9;               // link RX <- other board D10
const uint8_t LINK_TX_PIN    = 10;              // link TX -> other board D9
// A4 = SDA, A5 = SCL of the I2C LCD

// ---------------------------------------------------------------------------
// Other settings
// ---------------------------------------------------------------------------
const uint32_t DEBUG_BAUD = 115200;    // USB Serial Monitor
const uint32_t LINK_BAUD  = 9600;      // link between the two Arduinos
const uint8_t  LCD_ADDR_MAIN = 0x27;   // usual LCD backpack address
const uint8_t  LCD_ADDR_ALT  = 0x3F;   // other common address

const uint32_t TEST_TIME_MS    = 10000UL;  // length of the "watch" tests (1, 4, 5)
const uint8_t  DEBOUNCE_MS     = 30;       // a button must be stable this long
const uint16_t SERVO_MOVE_MS   = 600;      // power the servo this long, then detach
const uint16_t LINK_REPLY_MS   = 500;      // wait this long for each PONG
const uint8_t  LINK_PINGS      = 10;       // number of PINGs in the link test
const uint8_t  LDR_SAMPLES     = 20;       // LDR value = average of 20 readings ...
const uint16_t LDR_SAMPLE_US   = 2500;     // ... taken 2.5 ms apart (lights flicker at 100 Hz)

// ---------------------------------------------------------------------------
// Global objects and state
// ---------------------------------------------------------------------------
SoftwareSerial link(LINK_RX_PIN, LINK_TX_PIN);
LiquidCrystal_I2C lcdMain(LCD_ADDR_MAIN, 16, 2);
LiquidCrystal_I2C lcdAlt(LCD_ADDR_ALT, 16, 2);
Servo servo;                       // one Servo object, attached only while moving

// Servo angles, start values like config.h. Changed with test 7.
uint8_t lockAngle[3]   = {90, 90, 90};
uint8_t unlockAngle[3] = {0, 0, 0};
uint8_t currentAngle[3] = {90, 90, 90};   // last angle we sent to each servo

// Debounced state of one button (used by test 1).
// Declared here, before any function, so the Arduino IDE can use it.
struct Button {
  uint8_t pin;
  bool stable;          // debounced state (true = pressed)
  bool lastRaw;         // last raw reading
  uint32_t changedAt;   // time of the last raw change
  bool seenPressed;     // was it pressed at least once?
};

// Link line reader (non-blocking, small buffer)
char linkLine[20];
uint8_t linkLen = 0;
bool pongArrived = false;          // set when a "PONG <n>" line arrives
int  pongNumber = -1;              // the <n> of that PONG

// ---------------------------------------------------------------------------
// Link: read incoming characters without waiting. Answer PING, remember PONG.
// Call this as often as possible.
// ---------------------------------------------------------------------------
void handleLinkLine() {
  if (strncmp_P(linkLine, PSTR("PING "), 5) == 0) {
    link.print(F("PONG "));
    link.print(linkLine + 5);          // send back the same number
    link.print('\n');
  } else if (strncmp_P(linkLine, PSTR("PONG "), 5) == 0) {
    pongNumber = atoi(linkLine + 5);
    pongArrived = true;
  }
  // other lines are ignored
}

void serviceLink() {
  while (link.available()) {
    char c = link.read();
    if (c == '\r') continue;           // ignore carriage return
    if (c == '\n') {                   // end of line
      linkLine[linkLen] = '\0';
      if (linkLen > 0) handleLinkLine();
      linkLen = 0;
    } else if (linkLen < sizeof(linkLine) - 1) {
      linkLine[linkLen++] = c;
    } else {
      linkLen = 0;                     // line too long: throw it away
    }
  }
}

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

// Wait some milliseconds while still answering the link
void waitMs(uint32_t ms) {
  uint32_t start = millis();
  while (millis() - start < ms) serviceLink();
}

// Returns the next typed character, or 0 if none. Ignores \r and \n.
char readKey() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\r' && c != '\n') return c;
  }
  return 0;
}

// True if a button (to GND, INPUT_PULLUP) is pressed right now
bool isPressed(uint8_t pin) {
  return digitalRead(pin) == LOW;
}

// Read an analog pin twice: the first reading only settles the ADC
int readAnalog(uint8_t pin) {
  analogRead(pin);                     // dummy read
  return analogRead(pin);
}

// Average of LDR_SAMPLES readings taken LDR_SAMPLE_US apart
int readLdrAverage(uint8_t pin) {
  analogRead(pin);                     // dummy read after switching the input
  uint32_t sum = 0;
  for (uint8_t i = 0; i < LDR_SAMPLES; i++) {
    uint32_t start = micros();
    sum += analogRead(pin);
    serviceLink();
    while (micros() - start < LDR_SAMPLE_US) { }   // wait for the next sample
  }
  return sum / LDR_SAMPLES;
}

// Move one servo: attach, write, wait, detach (no jitter, no power spikes)
void moveServo(uint8_t i, uint8_t angle) {
  currentAngle[i] = angle;
  servo.attach(SERVO_PINS[i]);
  servo.write(angle);
  waitMs(SERVO_MOVE_MS);
  servo.detach();
}

void allLeds(uint8_t level) {
  for (uint8_t i = 0; i < 3; i++) digitalWrite(LED_PINS[i], level);
}

// ---------------------------------------------------------------------------
// Menu
// ---------------------------------------------------------------------------
void printMenu() {
  Serial.println();
  Serial.println(F("=== G3 Smart Pill Box - PATIENT self-test ==="));
  Serial.println(F(" 1 = buttons (finger D2, low SpO2 D4), 10 s"));
  Serial.println(F(" 2 = LEDs (D7, D8, D11)"));
  Serial.println(F(" 3 = buzzer (D12), 3 beeps"));
  Serial.println(F(" 4 = potentiometer (A3), 10 s"));
  Serial.println(F(" 5 = LDR lid sensors (A0, A1, A2), 10 s"));
  Serial.println(F(" 6 = LCD (I2C 0x27 / 0x3F)"));
  Serial.println(F(" 7 = servo adjust (interactive)"));
  Serial.println(F(" c = print servo angles for config.h"));
  Serial.println(F(" 8 = link test (other board must answer PING)"));
  Serial.println(F(" a = run 3, 2, 6 and print a summary"));
  Serial.println(F(" h or ? = this menu"));
}

// ---------------------------------------------------------------------------
// Test 1: buttons
// ---------------------------------------------------------------------------

// Update a button; returns true when the debounced state changed
bool updateButton(Button& b) {
  bool raw = isPressed(b.pin);
  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.changedAt = millis();
  }
  if (raw != b.stable && millis() - b.changedAt >= DEBOUNCE_MS) {
    b.stable = raw;
    if (raw) b.seenPressed = true;
    return true;
  }
  return false;
}

void printButton(const __FlashStringHelper* name, bool pressed) {
  Serial.print(name);
  Serial.println(pressed ? F("PRESSED") : F("released"));
}

void testButtons() {
  Serial.println(F("\n--- Test 1: buttons ---"));
  Serial.println(F("Press and release each button. Any key ends early."));
  Button finger = {FINGER_BTN_PIN, false, false, 0, false};
  Button spo2   = {SPO2_BTN_PIN,   false, false, 0, false};
  uint32_t start = millis();
  while (millis() - start < TEST_TIME_MS) {
    serviceLink();
    if (readKey()) break;
    if (updateButton(finger)) printButton(F("Finger: "), finger.stable);
    if (updateButton(spo2))   printButton(F("SpO2: "), spo2.stable);
  }
  if (finger.seenPressed && spo2.seenPressed) {
    Serial.println(F("Buttons: PASS"));
  } else {
    Serial.print(F("Buttons: FAIL - never pressed:"));
    if (!finger.seenPressed) Serial.print(F(" Finger (D2)"));
    if (!spo2.seenPressed)   Serial.print(F(" SpO2 (D4)"));
    Serial.println();
  }
}

// ---------------------------------------------------------------------------
// Test 2: LEDs
// ---------------------------------------------------------------------------
void testLeds() {
  Serial.println(F("\n--- Test 2: LEDs ---"));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(F("LED ")); Serial.print(i + 1);
    Serial.print(F(" (D")); Serial.print(LED_PINS[i]); Serial.println(F(") ON"));
    digitalWrite(LED_PINS[i], HIGH);
    waitMs(1000);
    digitalWrite(LED_PINS[i], LOW);
  }
  Serial.println(F("All LEDs ON"));
  allLeds(HIGH);
  waitMs(1000);
  allLeds(LOW);
  Serial.println(F("All LEDs OFF"));
  Serial.println(F("If an LED stays dark: move its wire from the pin to 5V. "
                   "Lights -> wire not in the pin hole; dark -> LED backwards or resistor/GND row."));
}

// ---------------------------------------------------------------------------
// Test 3: buzzer
// ---------------------------------------------------------------------------
void testBuzzer() {
  Serial.println(F("\n--- Test 3: buzzer ---"));
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    waitMs(150);
    digitalWrite(BUZZER_PIN, LOW);
    waitMs(200);
  }
  Serial.println(F("Buzzer: 3 beeps sent. Did you hear them?"));
}

// ---------------------------------------------------------------------------
// Test 4: potentiometer
// ---------------------------------------------------------------------------
void testPot() {
  Serial.println(F("\n--- Test 4: potentiometer ---"));
  Serial.println(F("Turn the pot slowly both ways. Any key ends early."));
  int minRaw = 1023;
  int maxRaw = 0;
  uint32_t start = millis();
  while (millis() - start < TEST_TIME_MS) {
    int raw = readAnalog(PULSE_POT_PIN);
    if (raw < minRaw) minRaw = raw;
    if (raw > maxRaw) maxRaw = raw;
    Serial.print(F("Pot raw ")); Serial.print(raw);
    Serial.print(F("  -> ")); Serial.print(map(raw, 0, 1023, 40, 140));
    Serial.println(F(" bpm"));
    // wait 300 ms, but stop at once if a key is typed
    uint32_t t = millis();
    bool key = false;
    while (millis() - t < 300 && !key) { serviceLink(); key = readKey() != 0; }
    if (key) break;
  }
  Serial.print(F("Pot min raw ")); Serial.print(minRaw);
  Serial.print(F(", max raw ")); Serial.println(maxRaw);
  Serial.println(F("Turn the pot fully both ways. Put the two end values into "
                   "POT_RAW_LOW / POT_RAW_HIGH in config.h if they are not about 0 and 1023."));
}

// ---------------------------------------------------------------------------
// Test 5: LDR lid sensors
// ---------------------------------------------------------------------------
void testLdrs() {
  Serial.println(F("\n--- Test 5: LDR lid sensors ---"));
  Serial.println(F("Brighter = higher value. Any key ends early."));
  int minVal[3] = {1023, 1023, 1023};
  int maxVal[3] = {0, 0, 0};
  uint32_t start = millis();
  while (millis() - start < TEST_TIME_MS) {
    uint32_t t = millis();
    for (uint8_t i = 0; i < 3; i++) {
      int v = readLdrAverage(LDR_PINS[i]);
      if (v < minVal[i]) minVal[i] = v;
      if (v > maxVal[i]) maxVal[i] = v;
      Serial.print(F("LDR")); Serial.print(i + 1);
      Serial.print('='); Serial.print(v); Serial.print(F("  "));
    }
    Serial.println();
    // the three readings take about 150 ms; wait for the rest of the 250 ms
    bool key = false;
    while (millis() - t < 250 && !key) { serviceLink(); key = readKey() != 0; }
    if (key) break;
  }
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(F("LDR")); Serial.print(i + 1);
    Serial.print(F(": min ")); Serial.print(minVal[i]);
    Serial.print(F(", max ")); Serial.println(maxVal[i]);
  }
  Serial.println(F("Run it again and open/close each lid: a lid should give a clearly "
                   "higher value when open than when closed."));
}

// ---------------------------------------------------------------------------
// Test 6: LCD. Returns true if an LCD answered on I2C.
// ---------------------------------------------------------------------------
bool i2cFound(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool testLcd() {
  Serial.println(F("\n--- Test 6: LCD ---"));
  Wire.begin();
  Wire.setWireTimeout(25000, true);    // never hang if the I2C bus is stuck
  bool atMain = i2cFound(LCD_ADDR_MAIN);
  bool alt  = i2cFound(LCD_ADDR_ALT);
  Serial.print(F("0x27: ")); Serial.println(atMain ? F("answered") : F("no answer"));
  Serial.print(F("0x3F: ")); Serial.println(alt  ? F("answered") : F("no answer"));
  if (!atMain && !alt) {
    Serial.println(F("No LCD on I2C: check VCC/GND (backlight should be on as soon as "
                     "it has power), SDA=A4, SCL=A5."));
    return false;
  }
  LiquidCrystal_I2C& lcd = atMain ? lcdMain : lcdAlt;
  lcd.init();
  Wire.setWireTimeout(25000, true);    // init() calls Wire.begin() again
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("G3 self-test"));
  lcd.setCursor(0, 1); lcd.print(F("LCD OK"));
  Serial.println(F("LCD: text sent, check the screen (\"G3 self-test\" / \"LCD OK\"). "
                   "Blocks or nothing: turn the contrast screw on the back."));
  return true;
}

// ---------------------------------------------------------------------------
// Test 7: servo adjust (interactive)
// ---------------------------------------------------------------------------
void printServo(uint8_t i) {
  Serial.print(F("Servo ")); Serial.print(i + 1);
  Serial.print(F(": angle ")); Serial.print(currentAngle[i]);
  Serial.print(F(" (lock ")); Serial.print(lockAngle[i]);
  Serial.print(F(", unlock ")); Serial.print(unlockAngle[i]);
  Serial.println(')');
}

// Change the angle of servo i by delta (kept in 0..180) and move it
void stepServo(uint8_t i, int delta) {
  int a = constrain((int)currentAngle[i] + delta, 0, 180);
  moveServo(i, a);
}

void servoAdjust() {
  Serial.println(F("\n--- Test 7: servo adjust ---"));
  Serial.println(F("WARNING: servos need their own 4xAA supply on the servo rail, "
                   "its GND joined to Arduino GND."));
  Serial.println(F("Keys: 1/2/3 select, l = lock, u = unlock, +/- = 5 deg, [/] = 1 deg,"));
  Serial.println(F("      s = store as lock, o = store as unlock, x = exit"));
  uint8_t sel = 0;                     // selected servo (0 = compartment 1)
  printServo(sel);
  while (true) {
    serviceLink();
    char k = readKey();
    if (k == 0) continue;
    switch (k) {
      case '1': case '2': case '3': sel = k - '1'; break;
      case 'l': moveServo(sel, lockAngle[sel]); break;
      case 'u': moveServo(sel, unlockAngle[sel]); break;
      case '+': stepServo(sel, 5); break;
      case '-': stepServo(sel, -5); break;
      case ']': stepServo(sel, 1); break;
      case '[': stepServo(sel, -1); break;
      case 's': lockAngle[sel] = currentAngle[sel]; break;
      case 'o': unlockAngle[sel] = currentAngle[sel]; break;
      case 'x':
        Serial.println(F("Servo adjust ended. Type c to print the angles."));
        return;
      default:
        Serial.println(F("Unknown key (1/2/3 l u + - [ ] s o x)"));
        continue;
    }
    printServo(sel);
  }
}

// c: print the angles as lines to paste into config.h
void printConfigAngles() {
  Serial.println(F("\n// paste into firmware/patient_unit/config.h:"));
  Serial.print(F("const uint8_t LOCK_ANGLE[3]   = {"));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(lockAngle[i]);
    Serial.print(i < 2 ? F(", ") : F("};\n"));
  }
  Serial.print(F("const uint8_t UNLOCK_ANGLE[3] = {"));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(unlockAngle[i]);
    Serial.print(i < 2 ? F(", ") : F("};\n"));
  }
}

// ---------------------------------------------------------------------------
// Test 8: link (the other board must answer "PING <n>" with "PONG <n>")
// ---------------------------------------------------------------------------
void testLink() {
  Serial.println(F("\n--- Test 8: link ---"));
  uint8_t ok = 0;
  for (uint8_t n = 1; n <= LINK_PINGS; n++) {
    pongArrived = false;
    link.print(F("PING ")); link.print(n); link.print('\n');
    Serial.print(F("PING ")); Serial.print(n); Serial.print(F(" -> "));
    bool answered = false;
    uint32_t start = millis();
    while (millis() - start < LINK_REPLY_MS && !answered) {
      serviceLink();
      if (pongArrived) {
        if (pongNumber == n) answered = true;
        pongArrived = false;           // a wrong number: keep waiting
      }
    }
    if (answered) {
      ok++;
      Serial.print(F("PONG after ")); Serial.print(millis() - start); Serial.println(F(" ms"));
    } else {
      Serial.println(F("no answer"));
    }
  }
  if (ok == LINK_PINGS) {
    Serial.print(F("Link: PASS (")); Serial.print(ok); Serial.print('/');
    Serial.print(LINK_PINGS); Serial.println(')');
  } else {
    Serial.print(F("Link: FAIL (")); Serial.print(ok); Serial.print('/');
    Serial.print(LINK_PINGS);
    Serial.println(F(") - check D10->other D9, D9<-other D10, GND-GND"));
  }
}

// ---------------------------------------------------------------------------
// a: run the non-interactive tests 3, 2, 6 and print a summary
// ---------------------------------------------------------------------------
void runAll() {
  testBuzzer();
  testLeds();
  bool lcdOk = testLcd();
  Serial.println(F("\n=== Summary ==="));
  Serial.println(F("Buzzer: check by ear (3 beeps)"));
  Serial.println(F("LEDs:   check by eye (1, 2, 3, then all)"));
  Serial.print(F("LCD:    "));
  Serial.println(lcdOk ? F("found on I2C, check the text") : F("FAIL - not found on I2C"));
}

// ---------------------------------------------------------------------------
// setup and loop
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(DEBUG_BAUD);
  link.begin(LINK_BAUD);
  pinMode(FINGER_BTN_PIN, INPUT_PULLUP);
  pinMode(SPO2_BTN_PIN, INPUT_PULLUP);
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(LED_PINS[i], OUTPUT);
    digitalWrite(LED_PINS[i], LOW);
  }
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, HIGH);  // on-board LED on = self-test is running
  printMenu();
}

void loop() {
  serviceLink();                       // always answer PING from the other board
  char k = readKey();
  if (k == 0) return;
  switch (k) {
    case '1': testButtons(); break;
    case '2': testLeds(); break;
    case '3': testBuzzer(); break;
    case '4': testPot(); break;
    case '5': testLdrs(); break;
    case '6': testLcd(); break;
    case '7': servoAdjust(); break;
    case 'c': case 'C': printConfigAngles(); break;
    case '8': testLink(); break;
    case 'a': case 'A': runAll(); break;
    case 'h': case 'H': case '?': printMenu(); return;
    default:
      Serial.println(F("Unknown command, type h for the menu."));
      return;
  }
  Serial.println(F("\nDone. Type a command (h = menu)."));
}
