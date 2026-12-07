// =============================================================================
// hardware.h - Patient Unit inputs and outputs
//   Locks  : 3 SG90 servos that hold the lids
//   Lids   : 3 LDRs that see if a lid is open (compartment becomes bright)
//   Vitals : simulated vital sign sensor (VITALS_SIM)
//   Leds   : compartment LEDs
//   Audio  : buzzer patterns + text of the spoken message (AUDIO_SERIAL)
// =============================================================================
#pragma once
#include <Arduino.h>

namespace Locks {
  void begin();                // lock all lids, servos moved one after another
  void lock(uint8_t i);
  void unlock(uint8_t i);
  bool moving(uint8_t i);      // true while the servo is being driven
  void update();               // call every loop
}

namespace Lids {
  void calibrate();            // measure the closed-lid brightness (lids must be closed!)
  void update();               // call every loop (reads every LDR_READ_MS)
  bool isOpen(uint8_t i);
  int  raw(uint8_t i);         // last reading 0..1023
  int  baseline(uint8_t i);    // calibrated closed-lid value
}

namespace Vitals {
  void begin();
  void update();               // call every loop (button debounce)
  bool fingerPresent();        // finger button held (debounced)
  int potRaw();                // raw potentiometer reading 0..1023
  uint8_t heartRate();         // POT_RAW_LOW..POT_RAW_HIGH mapped to HR_MIN_BPM..HR_MAX_BPM
  uint8_t spo2();              // 89 % if the low-SpO2 button is held, else 97..99 %
  bool abnormal(uint8_t hr, uint8_t spo2);
}

namespace Leds {
  void begin();
  void set(uint8_t i, bool on);
}

// Messages the box "says". With DFPlayer they would be mp3 files; in Plan B
// the box beeps and prints the text, and the PC dashboard speaks it.
enum AudioMsg : uint8_t {
  AUD_DOSE_TIME,       // "It is time for your <morning> medicine, compartment <one>."
  AUD_PLACE_FINGER,    // "Please place your finger on the sensor."
  AUD_MEASURE_DONE,    // "Measurement complete. Thank you. Please close the lid."
  AUD_TAKEN,           // short confirmation beep
  AUD_LOCKED,          // "This compartment is locked. It is not time yet."
  AUD_MISSED,          // "You missed your medicine. Your caregiver has been notified."
  AUD_UNLOCKED         // "Your caregiver unlocked your medicine. You can take it now."
};

namespace Audio {
  void begin();
  void say(AudioMsg msg, uint8_t compartment);
  void update();               // call every loop
}
