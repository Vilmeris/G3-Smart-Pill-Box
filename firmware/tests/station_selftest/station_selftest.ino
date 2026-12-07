// =============================================================================
// station_selftest.ino - Interactive hardware self-test of the CAREGIVER STATION
// G3 Smart Pill Box - COM0454 Embedded Systems
//
// How to use:
//   1. Upload this sketch to the station board.
//   2. Open the Serial Monitor at 115200 baud.
//   3. Type a command character and press Enter:
//        1 = buttons   2 = LEDs   3 = buzzer   4 = LCD   5 = link test
//        a = run 2, 3 and 4 in a row     h or ? = show the menu again
//
// While this sketch runs it always answers "PING <n>" on the link with
// "PONG <n>", so the patient board (patient_selftest) can test the link too.
// =============================================================================
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SoftwareSerial.h>

// ---------------------------------------------------------------------------
// Pins - must match firmware/caregiver_station/config.h
// ---------------------------------------------------------------------------
const uint8_t BTN_ACK_PIN    = 2;   // button to GND, INPUT_PULLUP (pressed = LOW)
const uint8_t BTN_UNLOCK_PIN = 3;
const uint8_t BTN_MUTE_PIN   = 4;
const uint8_t BUZZER_PIN     = 5;   // active buzzer, HIGH = sound
const uint8_t LED_GREEN_PIN  = 6;   // LEDs are active HIGH
const uint8_t LED_YELLOW_PIN = 7;
const uint8_t LED_RED_PIN    = 8;
const uint8_t LINK_RX_PIN    = 9;   // SoftwareSerial RX <- patient D10
const uint8_t LINK_TX_PIN    = 10;  // SoftwareSerial TX -> patient D9

const uint8_t LCD_ADDR_MAIN = 0x27; // PCF8574T backpack
const uint8_t LCD_ADDR_ALT  = 0x3F; // PCF8574AT backpack

// ---------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------
const uint32_t PC_BAUD          = 115200;
const uint32_t LINK_BAUD        = 9600;
const uint16_t DEBOUNCE_MS      = 30;
const uint32_t BUTTON_TEST_MS   = 10000UL;  // button test length
const uint16_t PONG_TIMEOUT_MS  = 500;      // wait this long for each PONG
const uint8_t  PING_COUNT       = 10;
const uint8_t  LINE_SIZE        = 24;       // longest link line we keep

// Button table, so the button test can use a loop
const uint8_t BUTTON_COUNT = 3;
const uint8_t BUTTON_PINS[BUTTON_COUNT] = {BTN_ACK_PIN, BTN_UNLOCK_PIN, BTN_MUTE_PIN};

// ---------------------------------------------------------------------------
// Global objects and state
// ---------------------------------------------------------------------------
SoftwareSerial link(LINK_RX_PIN, LINK_TX_PIN);
LiquidCrystal_I2C lcdMain(LCD_ADDR_MAIN, 16, 2);
LiquidCrystal_I2C lcdAlt(LCD_ADDR_ALT, 16, 2);

char    linkLine[LINE_SIZE];  // characters of the link line being received
uint8_t linkLen = 0;          // how many characters are in linkLine
int     pongWanted = -1;      // number of the PONG we wait for (-1 = none)
bool    pongSeen = false;     // set to true when that PONG arrives

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

// Prints the name of button number i (0 = ACK, 1 = UNLOCK, 2 = MUTE)
void printButtonName(uint8_t i) {
  if (i == 0)      Serial.print(F("ACK"));
  else if (i == 1) Serial.print(F("UNLOCK"));
  else             Serial.print(F("MUTE"));
}

// Returns true if a device acknowledges this I2C address
bool i2cFound(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// Prints an I2C address as "0x27"
void printHex(uint8_t value) {
  Serial.print(F("0x"));
  if (value < 16) Serial.print('0');
  Serial.print(value, HEX);
}

// ---------------------------------------------------------------------------
// Link handling (non-blocking)
// ---------------------------------------------------------------------------

// Called when a complete line has arrived on the link
void handleLinkLine(const char* line) {
  // "PING <n>" -> answer "PONG <n>" (so the other board's test can pass)
  if (strncmp_P(line, PSTR("PING "), 5) == 0) {
    link.print(F("PONG "));
    link.print(line + 5);
    link.print('\n');
    return;
  }
  // "PONG <n>" -> is it the answer our link test is waiting for?
  if (strncmp_P(line, PSTR("PONG "), 5) == 0 && pongWanted >= 0) {
    if (isDigit(line[5]) && atoi(line + 5) == pongWanted) pongSeen = true;
  }
}

// Reads all waiting link characters without blocking.
// Call this as often as possible (every loop and while waiting in tests).
void serviceLink() {
  while (link.available()) {
    char c = link.read();
    if (c == '\r') continue;               // ignore carriage returns
    if (c == '\n') {                       // end of line -> handle it
      linkLine[linkLen] = '\0';
      if (linkLen > 0) handleLinkLine(linkLine);
      linkLen = 0;
    } else if (linkLen < LINE_SIZE - 1) {  // keep the character if it fits
      linkLine[linkLen++] = c;
    }                                      // too long: extra characters are dropped
  }
}

// Waits ms milliseconds but keeps answering the link (use instead of delay)
void waitMs(uint32_t ms) {
  uint32_t start = millis();
  while (millis() - start < ms) serviceLink();
}

// ---------------------------------------------------------------------------
// Menu
// ---------------------------------------------------------------------------
void printMenu() {
  Serial.println();
  Serial.println(F("Commands (type one character, then Enter):"));
  Serial.println(F("  1 = buttons (10 s)"));
  Serial.println(F("  2 = LEDs"));
  Serial.println(F("  3 = buzzer"));
  Serial.println(F("  4 = LCD"));
  Serial.println(F("  5 = link test (patient board must run patient_selftest)"));
  Serial.println(F("  a = run 2, 3, 4 and print a summary"));
  Serial.println(F("  h or ? = this menu"));
}

// ---------------------------------------------------------------------------
// Test 1: buttons
// ---------------------------------------------------------------------------
void testButtons() {
  Serial.println(F("\n--- Test 1: buttons ---"));
  Serial.println(F("Press ACK (D2), UNLOCK (D3) and MUTE (D4). 10 s, any key ends early."));

  bool stable[BUTTON_COUNT];      // debounced state (true = pressed)
  bool lastRaw[BUTTON_COUNT];     // last raw reading
  uint32_t changedAt[BUTTON_COUNT];
  bool wasPressed[BUTTON_COUNT];  // seen pressed at least once

  for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
    stable[i] = (digitalRead(BUTTON_PINS[i]) == LOW);
    lastRaw[i] = stable[i];
    changedAt[i] = millis();
    wasPressed[i] = false;
  }

  uint32_t start = millis();
  while (millis() - start < BUTTON_TEST_MS) {
    serviceLink();

    // Any key (except line endings) ends the test early
    if (Serial.available()) {
      char c = Serial.read();
      if (c != '\r' && c != '\n') break;
    }

    for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
      bool raw = (digitalRead(BUTTON_PINS[i]) == LOW);
      if (raw != lastRaw[i]) {            // reading moved: restart debounce timer
        lastRaw[i] = raw;
        changedAt[i] = millis();
      }
      // Reading stayed the same long enough and differs from the stable state
      if (raw != stable[i] && millis() - changedAt[i] >= DEBOUNCE_MS) {
        stable[i] = raw;
        printButtonName(i);
        Serial.println(raw ? F(": PRESSED") : F(": released"));
        if (raw) wasPressed[i] = true;
      }
    }
  }

  // Result
  bool allPressed = true;
  for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
    if (!wasPressed[i]) allPressed = false;
  }
  if (allPressed) {
    Serial.println(F("Buttons: PASS"));
  } else {
    Serial.print(F("Buttons: FAIL - never pressed:"));
    for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
      if (!wasPressed[i]) { Serial.print(' '); printButtonName(i); }
    }
    Serial.println();
  }
}

// ---------------------------------------------------------------------------
// Test 2: LEDs
// ---------------------------------------------------------------------------
void testLeds() {
  Serial.println(F("\n--- Test 2: LEDs ---"));

  Serial.println(F("Green LED (D6) ON"));
  digitalWrite(LED_GREEN_PIN, HIGH);
  waitMs(1000);
  digitalWrite(LED_GREEN_PIN, LOW);

  Serial.println(F("Yellow LED (D7) ON"));
  digitalWrite(LED_YELLOW_PIN, HIGH);
  waitMs(1000);
  digitalWrite(LED_YELLOW_PIN, LOW);

  Serial.println(F("Red LED (D8) ON"));
  digitalWrite(LED_RED_PIN, HIGH);
  waitMs(1000);
  digitalWrite(LED_RED_PIN, LOW);

  Serial.println(F("All LEDs ON"));
  digitalWrite(LED_GREEN_PIN, HIGH);
  digitalWrite(LED_YELLOW_PIN, HIGH);
  digitalWrite(LED_RED_PIN, HIGH);
  waitMs(1000);
  digitalWrite(LED_GREEN_PIN, LOW);
  digitalWrite(LED_YELLOW_PIN, LOW);
  digitalWrite(LED_RED_PIN, LOW);
  Serial.println(F("All LEDs OFF"));

  Serial.println(F("If an LED stays dark: move its wire from the pin to 5V."));
  Serial.println(F("Lights -> wire not in the pin hole; dark -> LED backwards or resistor/GND row."));
}

// ---------------------------------------------------------------------------
// Test 3: buzzer
// ---------------------------------------------------------------------------
void testBuzzer() {
  Serial.println(F("\n--- Test 3: buzzer (D5) ---"));
  Serial.println(F("You should hear 3 short beeps."));
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    waitMs(150);
    digitalWrite(BUZZER_PIN, LOW);
    waitMs(250);
  }
}

// ---------------------------------------------------------------------------
// Test 4: LCD. Returns the address that answered, or 0 if none.
// ---------------------------------------------------------------------------
uint8_t testLcd() {
  Serial.println(F("\n--- Test 4: LCD (I2C) ---"));

  bool found27 = i2cFound(LCD_ADDR_MAIN);
  bool found3F = i2cFound(LCD_ADDR_ALT);
  printHex(LCD_ADDR_MAIN);
  Serial.println(found27 ? F(": answered") : F(": no answer"));
  printHex(LCD_ADDR_ALT);
  Serial.println(found3F ? F(": answered") : F(": no answer"));

  if (!found27 && !found3F) {
    Serial.println(F("No LCD on I2C: check VCC/GND (backlight should be on as soon as it has power), SDA=A4, SCL=A5."));
    return 0;
  }

  // Use the LCD object whose address answered (0x27 first)
  LiquidCrystal_I2C& lcd = found27 ? lcdMain : lcdAlt;
  lcd.init();
  Wire.setWireTimeout(25000, true);  // init() restarts Wire, set the timeout again
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("G3 self-test"));
  lcd.setCursor(0, 1);
  lcd.print(F("LCD OK"));

  Serial.println(F("LCD found: check the screen, it should show \"G3 self-test\" / \"LCD OK\"."));
  Serial.println(F("(Text not visible? Turn the blue contrast screw on the backpack.)"));
  return found27 ? LCD_ADDR_MAIN : LCD_ADDR_ALT;
}

// ---------------------------------------------------------------------------
// Test 5: link (PING / PONG with the patient board)
// ---------------------------------------------------------------------------
void testLink() {
  Serial.println(F("\n--- Test 5: link (SoftwareSerial D9/D10, 9600) ---"));
  uint8_t ok = 0;

  for (uint8_t n = 1; n <= PING_COUNT; n++) {
    pongWanted = n;
    pongSeen = false;

    // Send "PING <n>\n"
    link.print(F("PING "));
    link.print(n);
    link.print('\n');

    // Wait up to PONG_TIMEOUT_MS for "PONG <n>"
    uint32_t start = millis();
    while (!pongSeen && millis() - start < PONG_TIMEOUT_MS) serviceLink();

    Serial.print(F("PING "));
    Serial.print(n);
    if (pongSeen) {
      ok++;
      Serial.print(F(" -> PONG after "));
      Serial.print(millis() - start);
      Serial.println(F(" ms"));
    } else {
      Serial.println(F(" -> no answer"));
    }
    waitMs(100);  // short pause between pings
  }
  pongWanted = -1;

  if (ok == PING_COUNT) {
    Serial.println(F("Link: PASS (10/10)"));
  } else {
    Serial.print(F("Link: FAIL ("));
    Serial.print(ok);
    Serial.println(F("/10) - check D10->other D9, D9<-other D10, GND-GND"));
  }
}

// ---------------------------------------------------------------------------
// Command a: run LEDs, buzzer and LCD, then print a summary
// ---------------------------------------------------------------------------
void runAll() {
  testLeds();
  testBuzzer();
  uint8_t lcdAddr = testLcd();

  Serial.println(F("\n=== Summary ==="));
  Serial.println(F("LEDs:   done - check by eye"));
  Serial.println(F("Buzzer: done - check by ear"));
  Serial.print(F("LCD:    "));
  if (lcdAddr) {
    Serial.print(F("found at "));
    printHex(lcdAddr);
    Serial.println(F(" - check the screen"));
  } else {
    Serial.println(F("NOT FOUND"));
  }
}

// ---------------------------------------------------------------------------
// setup / loop
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(PC_BAUD);
  link.begin(LINK_BAUD);

  for (uint8_t i = 0; i < BUTTON_COUNT; i++) pinMode(BUTTON_PINS[i], INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_YELLOW_PIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);

  Wire.begin();
  Wire.setWireTimeout(25000, true);  // never hang if the I2C bus is stuck

  Serial.println(F("\n========================================"));
  Serial.println(F(" G3 Smart Pill Box - STATION self-test"));
  Serial.println(F("========================================"));
  printMenu();
}

void loop() {
  serviceLink();  // always answer PINGs from the patient board

  if (!Serial.available()) return;
  char cmd = Serial.read();
  if (cmd == '\r' || cmd == '\n') return;  // ignore line endings

  switch (cmd) {
    case '1': testButtons(); break;
    case '2': testLeds();    break;
    case '3': testBuzzer();  break;
    case '4': testLcd();     break;
    case '5': testLink();    break;
    case 'a':
    case 'A': runAll();      break;
    case 'h':
    case '?': printMenu();   return;
    default:
      Serial.print(F("Unknown command: "));
      Serial.println(cmd);
      printMenu();
      return;
  }
  Serial.println(F("\nDone. Type h for the menu."));
}
