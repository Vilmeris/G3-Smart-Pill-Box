// =============================================================================
// link.cpp - Wired serial link with checksum, ACK and retries (see link.h)
// IMPORTANT: shared file, identical in both unit folders.
// =============================================================================
#include "link.h"
#include "config.h"

// LINK_TIMER_RX = 0: SoftwareSerial (real board).
// LINK_TIMER_RX = 1: the link pin is sampled by a Timer2 interrupt instead.
//   Proteus' ATmega328P model never raises the pin-change interrupt that
//   SoftwareSerial needs, so the Proteus hex files are built with
//   -DLINK_TIMER_RX=1 (see proteus/hex/README.md).
#ifndef LINK_TIMER_RX
#define LINK_TIMER_RX 0
#endif

#if LINK_TIMER_RX

namespace {
  // ---- receiving: Timer2 samples the RX pin 4 times per bit ----
  const uint8_t RX_RING_SIZE = 64;
  volatile uint8_t rxRing[RX_RING_SIZE];
  volatile uint8_t rxHead = 0;     // written by the interrupt
  volatile uint8_t rxTail = 0;     // written by the main program
  volatile uint8_t* rxPinReg;
  uint8_t rxMask;
  bool rxBusy = false;             // a byte is being received
  uint8_t rxTick = 0;              // samples since the start bit was seen
  uint8_t rxBits = 0;
  uint8_t rxByte = 0;

  // ---- sending: bits are written with interrupts off, like SoftwareSerial ----
  volatile uint8_t* txPortReg;
  uint8_t txMask;
  const uint16_t TX_BIT_US = 1000000UL / LINK_BAUD - 1;   // -1 us for the loop itself

  static_assert(F_CPU / 8 / (4UL * LINK_BAUD) <= 256, "LINK_BAUD too low for Timer2");

  // Same functions as the SoftwareSerial object that link.cpp uses
  struct TimerSerial {
    void begin(uint32_t baud) {
      pinMode(LINK_RX_PIN, INPUT_PULLUP);
      pinMode(LINK_TX_PIN, OUTPUT);
      digitalWrite(LINK_TX_PIN, HIGH);   // idle level
      rxPinReg = portInputRegister(digitalPinToPort(LINK_RX_PIN));
      rxMask = digitalPinToBitMask(LINK_RX_PIN);
      txPortReg = portOutputRegister(digitalPinToPort(LINK_TX_PIN));
      txMask = digitalPinToBitMask(LINK_TX_PIN);

      uint8_t oldSREG = SREG;
      cli();
      TCCR2A = _BV(WGM21);                          // CTC mode, no output pins
      TCCR2B = _BV(CS21);                           // prescaler 8 -> 2 MHz
      TCNT2 = 0;
      OCR2A = (uint8_t)(F_CPU / 8 / (4UL * baud) - 1);   // 4 interrupts per bit
      TIMSK2 = _BV(OCIE2A);
      SREG = oldSREG;
    }

    int available() {
      return (uint8_t)(rxHead - rxTail + RX_RING_SIZE) % RX_RING_SIZE;
    }

    int read() {
      if (rxHead == rxTail) return -1;
      uint8_t b = rxRing[rxTail];
      rxTail = (rxTail + 1) % RX_RING_SIZE;
      return b;
    }

    void write(uint8_t b) {
      uint8_t oldSREG = SREG;
      cli();
      *txPortReg &= ~txMask;                        // start bit
      delayMicroseconds(TX_BIT_US);
      for (uint8_t i = 0; i < 8; i++) {             // data bits, LSB first
        if (b & 1) *txPortReg |= txMask;
        else       *txPortReg &= ~txMask;
        b >>= 1;
        delayMicroseconds(TX_BIT_US);
      }
      *txPortReg |= txMask;                         // stop bit
      delayMicroseconds(TX_BIT_US);
      SREG = oldSREG;
    }

    void write(const uint8_t* data, size_t len) {
      for (size_t i = 0; i < len; i++) write(data[i]);
    }
  };
}

// 4 samples per bit. The start bit is seen at tick 0 (0-1 sample after its
// falling edge), so bit centres are at ticks 2 (start), 6, 10 ... 34 (data)
// and 38 (stop).
ISR(TIMER2_COMPA_vect) {
  bool high = (*rxPinReg & rxMask) != 0;
  if (!rxBusy) {
    if (!high) { rxBusy = true; rxTick = 0; rxBits = 0; rxByte = 0; }
    return;
  }
  rxTick++;
  if (rxTick == 2) {                 // middle of the start bit
    if (high) rxBusy = false;        // only a glitch
    return;
  }
  if (rxTick < 6 || ((rxTick - 2) & 3) != 0) return;
  if (rxBits < 8) {
    rxByte >>= 1;
    if (high) rxByte |= 0x80;
    rxBits++;
  } else {                           // stop bit
    if (high) {
      uint8_t next = (rxHead + 1) % RX_RING_SIZE;
      if (next != rxTail) { rxRing[rxHead] = rxByte; rxHead = next; }
    }
    rxBusy = false;
  }
}

#else
#include <SoftwareSerial.h>
#endif

namespace {
  const uint8_t FRAME_START = 0xAA;
  const uint8_t MSG_SIZE = sizeof(Message);   // 14 bytes

#if LINK_TIMER_RX
  TimerSerial port;
#else
  SoftwareSerial port(LINK_RX_PIN, LINK_TX_PIN);
#endif
  MessageHandler handler = nullptr;

  // ---- receiving ----
  uint8_t rxBuf[MSG_SIZE + 1];   // 14 message bytes + checksum
  uint8_t rxIndex = 0;           // how many bytes of the current frame we have
  bool inFrame = false;          // true after the start byte was seen
  uint32_t lastByteMs = 0;       // to throw away half-received frames
  uint32_t lastRxMs = 0;
  uint8_t lastHandledSeq = 0;
  bool anyHandled = false;

  // ---- sending (small queue of reliable messages) ----
  Message queue[LINK_QUEUE_SIZE];
  uint8_t queueCount = 0;        // queue[0] is the message waiting for its ACK
  uint8_t tries = 0;             // how many times queue[0] was sent
  uint32_t lastSendMs = 0;
  uint8_t nextSeq = 1;
  uint16_t dropped = 0;

  // XOR of all bytes: a simple checksum that detects most transmission errors
  uint8_t checksum(const uint8_t* data, uint8_t len) {
    uint8_t x = 0;
    for (uint8_t i = 0; i < len; i++) x ^= data[i];
    return x;
  }

  void writeFrame(const Message& m) {
    const uint8_t* bytes = (const uint8_t*)&m;
    port.write(FRAME_START);
    port.write(bytes, MSG_SIZE);
    port.write(checksum(bytes, MSG_SIZE));
  }

  uint8_t takeSeq() {
    uint8_t s = nextSeq++;
    if (nextSeq == 0) nextSeq = 1;   // seq 0 is reserved for ACK frames
    return s;
  }

  void removeFirstFromQueue() {
    for (uint8_t i = 1; i < queueCount; i++) queue[i - 1] = queue[i];
    if (queueCount > 0) queueCount--;
    tries = 0;
  }

  // A complete frame with a correct checksum has arrived
  void onFrame(const Message& m) {
    lastRxMs = millis();

    if (m.type == MSG_ACK) {
      // The other unit confirms our message -> remove it from the queue
      if (queueCount > 0 && tries > 0 && m.ackSeq == queue[0].seq) removeFirstFromQueue();
      return;
    }

    // Answer every message with an ACK
    Message ack = makeMessage(MSG_ACK);
    ack.ackSeq = m.seq;
    writeFrame(ack);

    // Heartbeats are sent once without waiting for an ACK and are harmless to
    // handle twice, so they skip the duplicate check and do not overwrite
    // lastHandledSeq (else a retried reliable message after a heartbeat
    // would be handled a second time)
    if (m.type == MSG_HEARTBEAT) {
      if (handler) handler(m);
      return;
    }

    // Same seq as the last handled message = repeated frame, do not handle twice
    if (anyHandled && m.seq == lastHandledSeq) return;
    anyHandled = true;
    lastHandledSeq = m.seq;
    if (handler) handler(m);
  }

  void receiveBytes() {
    // Throw away a frame that stopped in the middle (e.g. cable unplugged)
    if (inFrame && millis() - lastByteMs > 50) inFrame = false;

    while (port.available()) {
      uint8_t b = port.read();
      lastByteMs = millis();
      if (!inFrame) {
        if (b == FRAME_START) { inFrame = true; rxIndex = 0; }
        continue;
      }
      rxBuf[rxIndex++] = b;
      if (rxIndex == MSG_SIZE + 1) {
        inFrame = false;
        if (checksum(rxBuf, MSG_SIZE) == rxBuf[MSG_SIZE]) {
          Message m;
          memcpy(&m, rxBuf, MSG_SIZE);
          onFrame(m);
        }
        // wrong checksum: frame is dropped, the sender will repeat it
      }
    }
  }

  void sendPending() {
    if (queueCount == 0) return;
    bool firstTry = (tries == 0);
    if (!firstTry && millis() - lastSendMs < LINK_ACK_TIMEOUT_MS) return;   // still waiting

    if (tries > LINK_RETRIES) {   // 1 try + LINK_RETRIES repeats without ACK -> give up
      dropped++;
      removeFirstFromQueue();
      return;
    }
    writeFrame(queue[0]);
    tries++;
    lastSendMs = millis();
  }
}

namespace Link {
  void begin(MessageHandler h) {
    handler = h;
    port.begin(LINK_BAUD);
    // Start with a random sequence number so that a restarted unit is not
    // mistaken for a repeated frame by the other unit.
    nextSeq = (uint8_t)random(1, 255);
    lastRxMs = millis();
  }

  void update() {
    receiveBytes();
    sendPending();
  }

  bool sendReliable(Message msg) {
    if (queueCount >= LINK_QUEUE_SIZE) { dropped++; return false; }
    msg.seq = takeSeq();
    queue[queueCount++] = msg;
    return true;
  }

  void sendOnce(Message msg) {
    msg.seq = takeSeq();
    writeFrame(msg);
  }

  uint32_t lastRxMillis() { return lastRxMs; }
  uint16_t droppedCount() { return dropped; }
}
