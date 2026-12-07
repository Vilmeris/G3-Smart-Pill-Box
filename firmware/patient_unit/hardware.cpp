// =============================================================================
// hardware.cpp - Patient Unit inputs and outputs (see hardware.h)
// =============================================================================
#include "hardware.h"
#include "config.h"
#include "protocol.h"
#include "beeper.h"
#include <Servo.h>
#include <avr/pgmspace.h>

// =============================================================================
// Locks - SG90 servos
// A servo is "attached" (receives pulses) only while it moves, then it is
// detached. This avoids jitter (the SoftwareSerial link briefly blocks the
// interrupts that make the servo pulses) and saves power. The plastic gears
// keep the arm in place over the lid.
// =============================================================================
namespace {
  Servo servos[NUM_COMPARTMENTS];
  uint8_t  targetAngle[NUM_COMPARTMENTS];
  bool     pending[NUM_COMPARTMENTS];     // a move is waiting to start
  uint32_t startAt[NUM_COMPARTMENTS];     // when the waiting move may start
  uint32_t movedAt[NUM_COMPARTMENTS];     // when the current move started
  bool     attached[NUM_COMPARTMENTS];

  void requestMove(uint8_t i, uint8_t angle, uint32_t delayMs) {
    targetAngle[i] = angle;
    pending[i] = true;
    startAt[i] = millis() + delayMs;
  }
}

namespace Locks {
  void begin() {
    for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) {
      requestMove(i, LOCK_ANGLE[i], i * SERVO_STAGGER_MS);   // one after another
    }
  }

  void lock(uint8_t i)   { requestMove(i, LOCK_ANGLE[i], 0); }
  void unlock(uint8_t i) { requestMove(i, UNLOCK_ANGLE[i], 0); }

  bool moving(uint8_t i) { return pending[i] || attached[i]; }

  void update() {
    uint32_t now = millis();
    for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) {
      if (pending[i] && (int32_t)(now - startAt[i]) >= 0) {
        pending[i] = false;
        if (!attached[i]) servos[i].attach(SERVO_PINS[i]);
        servos[i].write(targetAngle[i]);
        attached[i] = true;
        movedAt[i] = now;
      }
      if (attached[i] && now - movedAt[i] >= SERVO_MOVE_MS) {
        servos[i].detach();          // move finished, stop the pulses
        attached[i] = false;
      }
    }
  }
}

// =============================================================================
// Lids - LDR voltage dividers. More light -> lower LDR resistance -> higher
// reading. Opening a lid lets room light into the compartment.
// =============================================================================
namespace {
  int16_t  ldrRaw[NUM_COMPARTMENTS];
  int16_t  ldrBase16[NUM_COMPARTMENTS];   // baseline x16 (fixed point, for slow tracking)
  bool     lidOpen[NUM_COMPARTMENTS];
  uint32_t changeSince[NUM_COMPARTMENTS]; // when the reading started to disagree with lidOpen
  uint32_t ldrSum[NUM_COMPARTMENTS];      // samples added up since the last evaluation
  uint8_t  ldrCount = 0;
  uint32_t lastSampleUs = 0;
  uint32_t lastLdrRead = 0;
  uint32_t lastBaseTrack = 0;
}

// Room lights on the mains flicker 100 times per second, so one single reading
// can be about 30 off. The code therefore averages many readings spread over
// several flicker periods.
namespace Lids {
  void calibrate() {
    uint32_t sum[NUM_COMPARTMENTS] = {0, 0, 0};
    for (uint8_t k = 0; k < 32; k++) {   // 32 readings 1 ms apart = about 3 flicker periods
      for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) sum[i] += analogRead(LDR_PINS[i]);
      delay(1);                          // only here (start-up / Reset day), never in the loop
    }
    for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) {
      ldrBase16[i] = (int16_t)(sum[i] / 2);   // average x16 = sum / 32 * 16
      ldrRaw[i] = sum[i] / 32;
      lidOpen[i] = false;
      changeSince[i] = 0;
      ldrSum[i] = 0;
    }
    ldrCount = 0;
  }

  void update() {
    uint32_t us = micros();
    if (us - lastSampleUs >= LDR_SAMPLE_US) {   // collect one sample of each LDR
      lastSampleUs = us;
      for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) ldrSum[i] += analogRead(LDR_PINS[i]);
      ldrCount++;
    }

    uint32_t now = millis();
    if (now - lastLdrRead < LDR_READ_MS || ldrCount == 0) return;
    lastLdrRead = now;

    bool trackBase = (now - lastBaseTrack >= 1000);   // follow slow light changes once per second
    if (trackBase) lastBaseTrack = now;

    for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) {
      int16_t v = ldrSum[i] / ldrCount;        // average of the last LDR_READ_MS
      ldrSum[i] = 0;
      ldrRaw[i] = v;
      int16_t base = ldrBase16[i] / 16;

      // Hysteresis: different limits for "becomes open" and "becomes closed"
      bool looksOpen = lidOpen[i] ? (v > base + LDR_CLOSE_DELTA[i]) : (v > base + LDR_OPEN_DELTA[i]);

      if (looksOpen != lidOpen[i]) {
        if (changeSince[i] == 0) changeSince[i] = now;
        if (now - changeSince[i] >= LDR_STABLE_MS) {   // the change lasted long enough
          lidOpen[i] = looksOpen;
          changeSince[i] = 0;
        }
      } else {
        changeSince[i] = 0;
      }

      // While closed, let the baseline follow slow changes of the room light.
      // Up quickly (about 1/16 per second), down very slowly (1/256 per second):
      // a hand pressing the lid or a person's shadow makes the compartment
      // darker for a few seconds, and the normal closed value must not look
      // "open" afterwards.
      if (trackBase && !lidOpen[i] && !looksOpen) {
        int16_t diff16 = v * 16 - ldrBase16[i];
        ldrBase16[i] += (diff16 > 0) ? diff16 / 16 : diff16 / 256;
      }
    }
    ldrCount = 0;
  }

  bool isOpen(uint8_t i)  { return lidOpen[i]; }
  int  raw(uint8_t i)     { return ldrRaw[i]; }
  int  baseline(uint8_t i){ return ldrBase16[i] / 16; }
}

// =============================================================================
// Vitals - simulator for the MAX30102 (VITALS_SIM)
// =============================================================================
namespace {
  bool fingerStable = false;      // debounced finger button state
  bool fingerLastRaw = false;
  uint32_t fingerChangedAt = 0;
  const uint8_t DEBOUNCE_MS = 40; // contacts of a push button bounce for a few ms
}

namespace Vitals {
  void begin() {
    pinMode(FINGER_BTN_PIN, INPUT_PULLUP);   // pressed = LOW
    pinMode(SPO2_BTN_PIN, INPUT_PULLUP);
  }

  void update() {
    bool raw = digitalRead(FINGER_BTN_PIN) == LOW;
    if (raw != fingerLastRaw) { fingerLastRaw = raw; fingerChangedAt = millis(); }
    if (millis() - fingerChangedAt >= DEBOUNCE_MS) fingerStable = raw;
  }

  bool fingerPresent() { return fingerStable; }

  int potRaw() {
    // Dummy read first: after the mux switches, the ADC sample capacitor still
    // holds the voltage of the previous channel (the LDRs are read just before)
    analogRead(PULSE_POT_PIN);
    return analogRead(PULSE_POT_PIN);
  }

  uint8_t heartRate() {
    // Calibrated range; LOW may be larger than HIGH (pot wired the other way round)
    int16_t lo = min(POT_RAW_LOW, POT_RAW_HIGH);
    int16_t hi = max(POT_RAW_LOW, POT_RAW_HIGH);
    if (lo == hi) { lo = 0; hi = 1023; }      // invalid calibration: use the full range
    int16_t raw = potRaw();                   // read once (constrain() is a macro)
    raw = constrain(raw, lo, hi);
    long hr = (POT_RAW_LOW == POT_RAW_HIGH)
              ? map(raw, 0, 1023, HR_MIN_BPM, HR_MAX_BPM)
              : map(raw, POT_RAW_LOW, POT_RAW_HIGH, HR_MIN_BPM, HR_MAX_BPM);
    return constrain(hr, HR_MIN_BPM, HR_MAX_BPM);
  }

  uint8_t spo2() {
    if (digitalRead(SPO2_BTN_PIN) == LOW) return SPO2_LOW_VALUE;
    return 97 + random(0, 3);                // healthy value 97..99 %
  }

  bool abnormal(uint8_t hr, uint8_t sp) {
    return hr < HR_ALARM_LOW || hr > HR_ALARM_HIGH || sp < SPO2_ALARM_LOW;
  }
}

// =============================================================================
// Leds
// =============================================================================
namespace Leds {
  void begin() {
    for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) {
      pinMode(LED_PINS[i], OUTPUT);
      digitalWrite(LED_PINS[i], LOW);
    }
  }
  void set(uint8_t i, bool on) { digitalWrite(LED_PINS[i], on ? HIGH : LOW); }
}

// =============================================================================
// Audio - beep patterns (durations in ms: on, off, on, ...) stored in flash
// =============================================================================
namespace {
  const uint16_t PAT_THREE_SHORT[] PROGMEM = {120, 120, 120, 120, 120};
  const uint16_t PAT_ONE_LONG[]    PROGMEM = {700};
  const uint16_t PAT_TWO_SHORT[]   PROGMEM = {100, 100, 100};
  const uint16_t PAT_ONE_SHORT[]   PROGMEM = {80};
  const uint16_t PAT_TWO_LONG[]    PROGMEM = {400, 200, 400};

  const __FlashStringHelper* numberWord(uint8_t i) {
    switch (i) { case 0: return F("one"); case 1: return F("two"); default: return F("three"); }
  }
}

namespace Audio {
  void begin() { Beeper::begin(BUZZER_PIN); }

  void say(AudioMsg msg, uint8_t c) {
    Serial.print(F("[AUDIO] "));
    switch (msg) {
      case AUD_DOSE_TIME:
        Serial.print(F("It is time for your "));
        Serial.print(compartmentName(c));
        Serial.print(F(" medicine, compartment "));
        Serial.print(numberWord(c));
        Serial.println('.');
        Beeper::play(PAT_THREE_SHORT, 5);
        break;
      case AUD_PLACE_FINGER:
        Serial.println(F("Please place your finger on the sensor."));
        Beeper::play(PAT_ONE_LONG, 1);
        break;
      case AUD_MEASURE_DONE:
        Serial.println(F("Measurement complete. Thank you. Please close the lid."));
        Beeper::play(PAT_TWO_SHORT, 3);
        break;
      case AUD_TAKEN:
        Serial.println(F("(dose recorded)"));
        Beeper::play(PAT_ONE_SHORT, 1);
        break;
      case AUD_LOCKED:
        Serial.println(F("This compartment is locked. It is not time yet."));
        Beeper::play(PAT_TWO_LONG, 3);
        break;
      case AUD_MISSED:
        Serial.println(F("You missed your medicine. Your caregiver has been notified."));
        Beeper::play(PAT_TWO_LONG, 3);
        break;
      case AUD_UNLOCKED:
        Serial.println(F("Your caregiver unlocked your medicine. You can take it now."));
        Beeper::play(PAT_THREE_SHORT, 5);
        break;
    }
  }

  void update() { Beeper::update(); }
}
