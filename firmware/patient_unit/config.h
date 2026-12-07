// =============================================================================
// config.h - Settings of the PATIENT UNIT (pins, angles, thresholds, timings)
// G3 Smart Pill Box - COM0454 Embedded Systems
//
// Change values only here. Pins must match ROL_REHBERLERI/00_GENEL.md.
// =============================================================================
#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------------------
// Plan B feature flags (documentation of what this build uses)
// ---------------------------------------------------------------------------
#define LINK_SERIAL   1   // wired SoftwareSerial link instead of nRF24L01
#define VITALS_SIM    1   // potentiometer + buttons instead of MAX30102
#define RTC_SOFT      1   // software clock set from the PC instead of DS3231
#define AUDIO_SERIAL  1   // buzzer patterns here, spoken messages on the PC dashboard
#define DEMO_MODE     1   // 1 = short windows (about 1 minute) for the demo
#define LCD_PARALLEL  0   // the patient unit has no free pins for a parallel LCD

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------
const uint8_t FINGER_BTN_PIN = 2;     // button to GND: held = "finger on the sensor"
const uint8_t SPO2_BTN_PIN   = 4;     // button to GND: held = low SpO2 (89 %)
const uint8_t SERVO_PINS[3]  = {3, 5, 6};      // lid lock servos: morning, noon, evening
const uint8_t LED_PINS[3]    = {7, 8, 11};     // compartment LEDs (330 ohm resistors)
const uint8_t BUZZER_PIN     = 12;    // active buzzer
const uint8_t STATUS_LED_PIN = 13;    // on-board LED, blinks with every heartbeat
const uint8_t LDR_PINS[3]    = {A0, A1, A2};   // 5V - LDR - pin - 10k - GND
const uint8_t PULSE_POT_PIN  = A3;    // potentiometer = simulated heart rate
// A4 = SDA, A5 = SCL of the I2C LCD (fixed by the hardware)

#define LINK_RX_PIN 9                 // SoftwareSerial RX  <- station pin 10
#define LINK_TX_PIN 10                // SoftwareSerial TX  -> station pin 9

// ---------------------------------------------------------------------------
// Serial ports
// ---------------------------------------------------------------------------
const uint32_t DEBUG_BAUD = 115200;   // USB: debug messages, test commands
#define LINK_BAUD 9600                // link between the two Arduinos
#define LINK_ACK_TIMEOUT_MS 300       // wait this long for an ACK before repeating
#define LINK_RETRIES 3                // repeats after the first try
#define LINK_QUEUE_SIZE 6             // reliable messages waiting to be sent

// ---------------------------------------------------------------------------
// LCD (I2C backpack). The code tries the main address, then the other one.
// ---------------------------------------------------------------------------
#define LCD_I2C_ADDR     0x27
#define LCD_I2C_ALT_ADDR 0x3F

// ---------------------------------------------------------------------------
// Servo lock angles - CALIBRATE with firmware/tests/servo_calib
// (04_YAZILIM.md calibration table). LOCK = arm holds the lid, UNLOCK = lid free.
// ---------------------------------------------------------------------------
const uint8_t LOCK_ANGLE[3]   = {90, 90, 90};
const uint8_t UNLOCK_ANGLE[3] = {0, 0, 0};
const uint16_t SERVO_MOVE_MS  = 700;   // power the servo this long, then release it (detach)
const uint16_t SERVO_STAGGER_MS = 400; // at start-up move the servos one after another

// ---------------------------------------------------------------------------
// Lid sensors (LDR). At start-up, and again with CMD RESET ("Reset day"), the
// code measures each compartment with the lid CLOSED (baseline).
// Lid open = reading above baseline + LDR_OPEN_DELTA.
// Tuning: type CMD STATUS in the patient's Serial Monitor. It prints
// "LDR <now> (closed <baseline>)". Note the largest (now - closed) with the
// lids closed (room light, shadows) and the smallest one with a lid open, and
// pick LDR_OPEN_DELTA between them. Larger = less sensitive.
// ---------------------------------------------------------------------------
// Measured on the real box (5 Dec, room ceiling light on, averaged readings):
//   lid open minus closed: Morning ~280, Noon ~175, Evening ~475
//   closed lid moves by up to ~+50 (how the lid sits, shadows, a neighbour lid open)
const int16_t  LDR_OPEN_DELTA[3]  = {120, 100, 150};   // brighter than baseline by this much -> open
const int16_t  LDR_CLOSE_DELTA[3] = {70, 60, 80};      // back below baseline + this -> closed (hysteresis)
const uint16_t LDR_STABLE_MS   = 200;  // a change must last this long (debounce)
const uint16_t LDR_READ_MS     = 50;   // evaluate the LDRs every 50 ms ...
const uint16_t LDR_SAMPLE_US   = 2500; // ... with the average of samples taken every 2.5 ms
                                       // (room lights flicker at 100 Hz, one reading is not enough)

// ---------------------------------------------------------------------------
// Dose timing
// ---------------------------------------------------------------------------
#if DEMO_MODE
const uint32_t DOSE_WINDOW_MS = 60000UL;   // demo: 1 minute to open the lid
const uint32_t LATE_WINDOW_MS = 60000UL;   // demo: 1 minute after remote unlock
#else
const uint32_t DOSE_WINDOW_MS = 30UL * 60000UL;   // 30 minutes
const uint32_t LATE_WINDOW_MS = 15UL * 60000UL;   // 15 minutes
#endif
const uint32_t DUE_REMINDER_MS = 20000UL;   // repeat the reminder beeps while due
const uint16_t LOCK_DELAY_MS   = 1000;      // lid closed this long -> lock it
const uint16_t TAMPER_GRACE_MS = 2000;      // ignore the LDR right after locking
const uint16_t TAMPER_CONFIRM_MS = 1000;    // a locked lid must look open this long -> TAMPER (shadows are shorter)

// Default dose times (used until the dashboard sends new ones)
const uint8_t DEFAULT_HOUR[3]   = {8, 13, 20};
const uint8_t DEFAULT_MINUTE[3] = {0, 0, 0};

// ---------------------------------------------------------------------------
// Vital signs (simulated)
// ---------------------------------------------------------------------------
const uint16_t VITAL_MEASURE_MS = 5000;   // finger must stay 5 s
const uint8_t  HR_MIN_BPM = 40;           // potentiometer range
const uint8_t  HR_MAX_BPM = 140;
// Raw readings at the two ends of the pot (read them with CMD STATUS).
// HR_MIN_BPM..HR_MAX_BPM is mapped onto this range; defaults keep the old behaviour.
const int16_t  POT_RAW_LOW  = 0;
const int16_t  POT_RAW_HIGH = 1023;
const uint8_t  HR_ALARM_LOW  = 50;        // alarm limits (proposal: <50 or >120 bpm, SpO2 <92 %)
const uint8_t  HR_ALARM_HIGH = 120;
const uint8_t  SPO2_ALARM_LOW = 92;
const uint8_t  SPO2_LOW_VALUE = 89;       // value when the low-SpO2 button is held

// ---------------------------------------------------------------------------
// Periodic tasks
// ---------------------------------------------------------------------------
const uint32_t HEARTBEAT_MS = 10000UL;    // heartbeat to the station
const uint16_t DISPLAY_MS   = 300;        // LCD refresh
const uint32_t LINK_TIMEOUT_MS = 30000UL; // no answer from the station this long -> "Link lost"
