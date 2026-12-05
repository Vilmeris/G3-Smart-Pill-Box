// =============================================================================
// link_rx_probe.ino - Proteus diagnostic for the station's link input (D9)
// G3 Smart Pill Box - COM0454 Embedded Systems
//
// Load this hex into the STATION Arduino (ARD2) instead of
// caregiver_station.ino.hex, keep the patient unit as it is, and watch the
// station Virtual Terminal (115200 baud). It shows:
//   - every byte received on D9 with SoftwareSerial (9600), in hex,
//     one frame per line (frames start with AA)
//   - every 2 s: number of received bytes, how often a simple polling loop
//     saw D9 change, the current D9 level and the pin-change interrupt
//     registers that SoftwareSerial needs (PCICR bit 0, PCMSK0 bit 1)
//
// Reading the result:
//   rx bytes > 0, lines start with "AA"  -> SoftwareSerial receives fine
//   rx bytes = 0, D9 changes > 0         -> D9 toggles but the interrupt
//                                           never fires
//   rx bytes = 0, D9 changes = 0         -> the station never sees D9 change
// =============================================================================
#include <SoftwareSerial.h>

SoftwareSerial link(9, 10);   // RX = D9 (from patient D10), TX = D10 (unused)

uint32_t rxBytes = 0;     // bytes delivered by SoftwareSerial
uint32_t pollEdges = 0;   // level changes of D9 seen by polling in loop()
uint8_t lastLevel = HIGH;
uint32_t lastReport = 0;
uint8_t column = 0;       // bytes printed on the current line

void setup() {
  Serial.begin(115200);
  link.begin(9600);
  lastLevel = digitalRead(9);
  Serial.println(F("=== link_rx_probe: listening on D9 at 9600 ==="));
}

void loop() {
  // Print received bytes in hex, a new line before every frame start byte
  while (link.available()) {
    uint8_t b = link.read();
    rxBytes++;
    if (b == 0xAA && column > 0) { Serial.println(); column = 0; }
    if (b < 0x10) Serial.print('0');
    Serial.print(b, HEX);
    Serial.print(' ');
    column++;
  }

  // Count level changes of D9 without interrupts
  uint8_t level = digitalRead(9);
  if (level != lastLevel) { pollEdges++; lastLevel = level; }

  // Status line every 2 s
  if (millis() - lastReport >= 2000) {
    lastReport = millis();
    if (column > 0) { Serial.println(); column = 0; }
    Serial.print(F("[t="));
    Serial.print(millis() / 1000);
    Serial.print(F("s] rx bytes="));
    Serial.print(rxBytes);
    Serial.print(F("  D9 changes="));
    Serial.print(pollEdges);
    Serial.print(F("  D9 now="));
    Serial.print(digitalRead(9));
    Serial.print(F("  PCICR="));
    Serial.print(PCICR, BIN);
    Serial.print(F("  PCMSK0="));
    Serial.println(PCMSK0, BIN);
  }
}
