// =============================================================================
// G3 Smart Pill Box - PATIENT UNIT (Arduino Uno #1, inside the pill box)
// COM0454 Embedded Systems, Fall 2026
//
// What this unit does:
//   - keeps the time (software clock set from the PC) and the dose schedule
//   - locks the three compartment lids with SG90 servos and opens only the
//     compartment whose dose time has come (overdose protection)
//   - checks with an LDR under each lid that the lid was really opened
//   - "measures" heart rate and SpO2 (simulated with a potentiometer and buttons)
//   - reminds the patient with LEDs, beeps and the LCD
//   - reports every event to the Caregiver Station over the wired serial link
//     and sends a heartbeat every 10 seconds
//
// Files:
//   config.h      all pins, angles, thresholds and timings
//   protocol.h    message format shared with the station
//   link.*        serial link with checksum, ACK and retries
//   schedule.*    software clock, dose times, EEPROM storage
//   dose_fsm.*    dose state machine of each compartment
//   hardware.*    servos, LDRs, vital sign simulator, LEDs, buzzer messages
//   display.*     LCD content, lcd_panel.* LCD driver
//   beeper.*      non-blocking buzzer patterns
//   cmd_parser.*  text commands for testing from the Serial Monitor
//
// Rules: no delay() in the main loop, no String objects, texts in flash (F()).
// IMPORTANT: start the unit with all three lids CLOSED (LDR calibration).
// CMD RESET ("Reset day") calibrates again, also with the lids closed.
// =============================================================================
#include "config.h"
#include "protocol.h"
#include "link.h"
#include "schedule.h"
#include "dose_fsm.h"
#include "hardware.h"
#include "display.h"
#include "cmd_parser.h"

LineReader usbReader;          // test commands typed in the Serial Monitor
uint32_t lastHeartbeat = 0;
uint32_t lastSecond = 0;
bool startupReportSent = false;

// -----------------------------------------------------------------------------
// Messages to the station
// -----------------------------------------------------------------------------

// Heartbeat: "I am alive", with the clock and the states of the three compartments
void sendHeartbeat() {
  uint8_t states[NUM_COMPARTMENTS];
  for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) states[i] = Doses::state(i);
  Message m = makeMessage(MSG_HEARTBEAT);
  m.heartRate = packStates(states);
  m.timestamp = Schedule::now();          // 0 tells the station that our clock is not set
  Link::sendOnce(m);
  digitalWrite(STATUS_LED_PIN, !digitalRead(STATUS_LED_PIN));   // blink the on-board LED
}

// Measures the closed-lid brightness again and prints it (lids must be closed)
void calibrateLids() {
  Lids::calibrate();
  for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) {
    Serial.print(F("[LDR] "));
    Serial.print(compartmentName(i));
    Serial.print(F(" closed value = "));
    Serial.println(Lids::baseline(i));
  }
}

// Dose time of compartment i (so the station and the dashboard know the schedule)
void sendSchedule(uint8_t i) {
  Message m = makeMessage(MSG_SCHEDULE, i);
  m.hour = Schedule::hour(i);
  m.minute = Schedule::minute(i);
  Link::sendReliable(m);
}

// -----------------------------------------------------------------------------
// Commands - from the station over the link, or typed in the Serial Monitor
// -----------------------------------------------------------------------------
void handleCommand(const Message& m) {
  switch (m.type) {
    case CMD_SET_TIME: {
      uint32_t before = Schedule::now();
      bool bigJump = !Schedule::timeSet() ||
                     (m.timestamp > before ? m.timestamp - before : before - m.timestamp) > 120;
      Schedule::setTime(m.timestamp);
      Doses::onTimeSet(bigJump);
      if (bigJump) {
        uint16_t t = Schedule::minuteOfDay();
        char l1[17], l2[17];
        strcpy_P(l1, PSTR("Clock set"));
        snprintf_P(l2, sizeof(l2), PSTR("%02u:%02u"), t / 60, t % 60);
        Display::flash(l1, l2, 2000);
      }
      Serial.print(F("[CLOCK] set, minute of day = "));
      Serial.println(Schedule::minuteOfDay());
      break;
    }
    case CMD_DEMO_TRIGGER:
      if (!Doses::demoTrigger(m.compartment)) Serial.println(F("[CMD] demo ignored: lid is open"));
      break;
    case CMD_REMOTE_UNLOCK:
      if (!Doses::remoteUnlock(m.compartment)) Serial.println(F("[CMD] unlock ignored: dose is not missed"));
      break;
    case CMD_SET_SCHEDULE: {
      Schedule::setDoseTime(m.compartment, m.hour, m.minute);
      sendSchedule(m.compartment);
      char l1[17], l2[17];
      snprintf_P(l1, sizeof(l1), PSTR("Dose %u time"), m.compartment + 1);
      snprintf_P(l2, sizeof(l2), PSTR("set to %02u:%02u"), m.hour, m.minute);
      Display::flash(l1, l2, 2000);
      break;
    }
    case CMD_STATUS_REQUEST:
      sendHeartbeat();
      for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) sendSchedule(i);
      break;
    case CMD_RESET_DAY:
      calibrateLids();      // "Reset day" is pressed with the lids closed: learn the room light again
      Doses::resetDay();
      sendHeartbeat();
      break;
    default:
      break;   // messages for the station are ignored here
  }
}

// Called by the link for every message from the station
void onLinkMessage(const Message& m) {
  handleCommand(m);
}

// Test commands typed in the Serial Monitor (same syntax as on the station)
void readUsbCommands() {
  if (!usbReader.read(Serial)) return;
  Message m;
  const __FlashStringHelper* error = nullptr;
  if (parseCommand(usbReader.line(), m, error)) {
    if (m.type == CMD_STATUS_REQUEST) {          // print the status locally
      for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) {
        Serial.print(F("[STATUS] "));
        Serial.print(compartmentName(i));
        Serial.print(F(": "));
        Serial.print(stateName(Doses::state(i)));
        Serial.print(F(", dose time "));
        Serial.print(Schedule::hour(i));
        Serial.print(':');
        if (Schedule::minute(i) < 10) Serial.print('0');
        Serial.print(Schedule::minute(i));
        Serial.print(F(", LDR "));
        Serial.print(Lids::raw(i));
        Serial.print(F(" (closed "));
        Serial.print(Lids::baseline(i));
        Serial.println(Lids::isOpen(i) ? F(", OPEN)") : F(", closed)"));
      }
      Serial.print(F("[STATUS] Pot raw "));
      Serial.print(Vitals::potRaw());
      Serial.print(F(" -> HR "));
      Serial.print(Vitals::heartRate());
      Serial.print(F(" bpm (calib "));
      Serial.print(POT_RAW_LOW);
      Serial.print(F(".."));
      Serial.print(POT_RAW_HIGH);
      Serial.println(')');
    }
    handleCommand(m);
    Serial.println(F("[CMD] OK"));
  } else {
    Serial.print(F("[CMD] error: "));
    Serial.println(error);
  }
}

// -----------------------------------------------------------------------------
void setup() {
  Serial.begin(DEBUG_BAUD);
  Serial.println(F("\n=== G3 Smart Pill Box - Patient Unit ==="));
  pinMode(STATUS_LED_PIN, OUTPUT);
  randomSeed(analogRead(PULSE_POT_PIN) ^ micros());   // random start for message numbers

  Schedule::begin();       // dose times and saved states from EEPROM
  Leds::begin();
  Vitals::begin();
  Audio::begin();
  Display::begin();
  calibrateLids();         // lids must be closed now
  Locks::begin();          // lock all lids
  Doses::begin();          // restore the dose states
  Link::begin(onLinkMessage);

  Serial.println(F("Type CMD STATUS, CMD DEMO 1, CMD UNLOCK 1, CMD TIME <unix> ..."));
}

void loop() {
  uint32_t now = millis();

  Link::update();          // receive messages, send ACKs and retries
  Lids::update();          // read the LDRs
  Vitals::update();        // finger button debounce
  Locks::update();         // drive / release the servos
  Doses::update();         // state machines
  Audio::update();         // buzzer patterns
  Display::update();       // LCD
  readUsbCommands();

  // Once, shortly after start-up: tell the station our state and schedule
  if (!startupReportSent && now > 1500) {
    startupReportSent = true;
    sendHeartbeat();
    for (uint8_t i = 0; i < NUM_COMPARTMENTS; i++) sendSchedule(i);
  }

  if (now - lastSecond >= 1000) {          // once per second: dose times, new day
    lastSecond = now;
    Doses::everySecond();
  }

  if (now - lastHeartbeat >= HEARTBEAT_MS) {
    lastHeartbeat = now;
    sendHeartbeat();
  }
}
