/*
  ESP32 PROTOCOL TRAINER
  ======================
  Turns a 30-pin "ESP32S" / ESP32 DevKit board into a practice signal
  source for an oscilloscope with serial decode (written for the
  Hantek DSO2D15, but any decoding scope will do).

  Ten times a second it sends one fixed, known message on each of
  five protocols, each on its own pins. Put the probe on the pin,
  set up the scope, and you know exactly what the decode should say.

    PROTOCOL  PIN(S) ON THE BOARD            MESSAGE (hex)
    --------  -----------------------------  -------------------------
    UART      TX2                            48 45 4C 4C 4F  ("HELLO")
    I2C       D22 = SCL, D21 = SDA           addr 50 write: C0 FF EE
    SPI       D18 = clock, D23 = data        DE AD BE EF
              (D5 = chip select)
    CAN       D27  (jumper D27 to D26!)      ID 123: 11 22 .. 88
                                             ID 456: 2-byte counter
    LIN       D33                            ID 10: 12 34, checksum 69

  THE ONLY WIRING NEEDED: one jumper wire from D27 to D26.
  (The CAN controller must "hear" its own transmission.)

  No extra libraries are needed. In the Arduino IDE choose
  Tools > Board > esp32 > "DOIT ESP32 DEVKIT V1" (or "ESP32 Dev
  Module"), then Upload. Open the Serial Monitor at 115200 baud to
  see status and to type commands (h = help).

  All signals are 0 V / 3.3 V logic level. Do NOT connect any of
  these pins to a car. This sketch is for the bench only.
*/

#include <Arduino.h>
#include <SPI.h>
#include "driver/twai.h"   // the ESP32's built-in CAN controller

// ----------------------------------------------------------------
// Pin numbers (the number after the "D" printed on the board)
// ----------------------------------------------------------------
const int PIN_LED      = 2;    // blue on-board LED (heartbeat)

const int PIN_UART_TX  = 17;   // printed "TX2" on the board
const int PIN_UART_RX  = 16;   // printed "RX2" (not used)

const int PIN_I2C_SDA  = 21;   // D21
const int PIN_I2C_SCL  = 22;   // D22

const int PIN_SPI_CLK  = 18;   // D18
const int PIN_SPI_MOSI = 23;   // D23  (data out)
const int PIN_SPI_MISO = 19;   // D19  (data in, not used)
const int PIN_SPI_CS   = 5;    // D5   (chip select, low = active)

const int PIN_CAN_TX   = 27;   // D27  <-- probe here
const int PIN_CAN_RX   = 26;   // D26  <-- jumper to D27

const int PIN_LIN_TX   = 33;   // D33
const int PIN_LIN_RX   = 32;   // D32  (not used)

// ----------------------------------------------------------------
// The messages
// ----------------------------------------------------------------
const char    UART_TEXT[]   = "HELLO";

const uint8_t I2C_ADDRESS   = 0x50;                  // 7-bit address
const uint8_t I2C_DATA[]    = { 0xC0, 0xFF, 0xEE };

const uint8_t SPI_DATA[]    = { 0xDE, 0xAD, 0xBE, 0xEF };
const uint32_t SPI_HZ       = 100000;                // 100 kHz clock

const uint32_t CAN_ID_FIXED = 0x123;
const uint8_t  CAN_DATA[8]  = { 0x11, 0x22, 0x33, 0x44,
                                0x55, 0x66, 0x77, 0x88 };
const uint32_t CAN_ID_COUNT = 0x456;                 // counter frame

const uint8_t LIN_ID        = 0x10;
const uint8_t LIN_DATA[]    = { 0x12, 0x34 };
const uint32_t LIN_BAUD     = 19200;

const uint32_t REPEAT_MS    = 100;   // send everything every 100 ms

// ----------------------------------------------------------------
// Things that can be changed from the Serial Monitor
// ----------------------------------------------------------------
const uint32_t UART_BAUDS[] = { 9600, 19200, 115200 };
const int      CAN_KBITS[]  = { 500, 250, 125 };

int  uartBaudIndex = 0;        // start at 9600
int  canRateIndex  = 0;        // start at 500 kbit/s
bool canMystery    = false;    // true = rate is hidden (exercise)

// ----------------------------------------------------------------
// Status counters, printed once a second
// ----------------------------------------------------------------
bool     canRunning   = false;
uint32_t canSentOk    = 0;     // frames heard back through jumper
uint32_t canProblems  = 0;
uint16_t canCounter   = 0;
int      i2cAcks      = 0;     // ACKs seen in the last I2C message
uint32_t cycles       = 0;

// ================================================================
//  UART  (plain serial, 8 data bits, no parity, 1 stop bit)
// ================================================================
void uartBegin() {
  Serial2.begin(UART_BAUDS[uartBaudIndex], SERIAL_8N1,
                PIN_UART_RX, PIN_UART_TX);
}

void uartSend() {
  Serial2.print(UART_TEXT);
}

// ================================================================
//  I2C  (generated "by hand" so the whole message is always sent,
//        even though no chip is there to answer)
//
//  Both lines are open-drain with a pull-up, exactly like a real
//  I2C bus, so it is safe to hang a real I2C device on them.
//  Speed is about 10 kHz.
// ================================================================
const int I2C_HALF_BIT_US = 50;

void i2cWait()     { delayMicroseconds(I2C_HALF_BIT_US); }
void sdaRelease()  { digitalWrite(PIN_I2C_SDA, HIGH); }  // floats up
void sdaLow()      { digitalWrite(PIN_I2C_SDA, LOW);  }
void sclRelease()  { digitalWrite(PIN_I2C_SCL, HIGH); }
void sclLow()      { digitalWrite(PIN_I2C_SCL, LOW);  }

void i2cBegin() {
  pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN | PULLUP);
  pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN | PULLUP);
  sdaRelease();
  sclRelease();
}

// START = data line falls while the clock is high
void i2cStart() {
  sdaRelease(); sclRelease(); i2cWait();
  sdaLow();                   i2cWait();
  sclLow();                   i2cWait();
}

// STOP = data line rises while the clock is high
void i2cStop() {
  sdaLow();                   i2cWait();
  sclRelease();               i2cWait();
  sdaRelease();               i2cWait();
}

// Send 8 bits, most significant first, then read the ACK bit.
// Returns true if a device pulled the data line low (ACK).
bool i2cWriteByte(uint8_t value) {
  for (int bit = 7; bit >= 0; bit--) {
    if (value & (1 << bit)) sdaRelease(); else sdaLow();
    i2cWait();
    sclRelease(); i2cWait();          // receiver reads the bit here
    sclLow();
  }
  sdaRelease();                       // 9th clock: let a device answer
  i2cWait();
  sclRelease(); i2cWait();
  bool ack = (digitalRead(PIN_I2C_SDA) == LOW);
  sclLow();
  i2cWait();
  return ack;
}

void i2cSend() {
  int acks = 0;
  i2cStart();
  // first byte = 7-bit address, then a 0 meaning "write"
  if (i2cWriteByte((uint8_t)(I2C_ADDRESS << 1))) acks++;
  for (size_t i = 0; i < sizeof(I2C_DATA); i++) {
    if (i2cWriteByte(I2C_DATA[i])) acks++;
  }
  i2cStop();
  i2cAcks = acks;
}

// ================================================================
//  SPI  (mode 0: clock idles low, data is read on the rising edge,
//        most significant bit first)
// ================================================================
void spiBegin() {
  SPI.begin(PIN_SPI_CLK, PIN_SPI_MISO, PIN_SPI_MOSI, -1);
  pinMode(PIN_SPI_CS, OUTPUT);
  digitalWrite(PIN_SPI_CS, HIGH);
}

void spiSend() {
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_SPI_CS, LOW);
  SPI.writeBytes(SPI_DATA, sizeof(SPI_DATA));
  digitalWrite(PIN_SPI_CS, HIGH);
  SPI.endTransaction();
}

// ================================================================
//  CAN  (the ESP32 calls its CAN controller "TWAI")
//
//  "No-ack" self-test mode: a lone CAN node normally re-sends
//  forever because nobody acknowledges it. In this mode it sends
//  each frame once. The jumper D27 -> D26 lets the controller hear
//  itself, which CAN requires.
//
//  The pin carries logic-level CAN: 3.3 V when idle ("recessive"),
//  0 V for a "dominant" bit. That is the same way up as the CAN-L
//  wire in a car.
// ================================================================
const twai_timing_config_t CAN_T500 = TWAI_TIMING_CONFIG_500KBITS();
const twai_timing_config_t CAN_T250 = TWAI_TIMING_CONFIG_250KBITS();
const twai_timing_config_t CAN_T125 = TWAI_TIMING_CONFIG_125KBITS();

void canEnd() {
  if (!canRunning) return;
  twai_stop();                 // fails harmlessly if bus-off
  twai_driver_uninstall();
  canRunning = false;
}

void canBegin() {
  canEnd();
  twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NO_ACK);
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  const twai_timing_config_t *timing = &CAN_T500;
  if (CAN_KBITS[canRateIndex] == 250) timing = &CAN_T250;
  if (CAN_KBITS[canRateIndex] == 125) timing = &CAN_T125;

  if (twai_driver_install(&general, timing, &filter) != ESP_OK) {
    Serial.println("CAN: driver install FAILED");
    return;
  }
  if (twai_start() != ESP_OK) {
    Serial.println("CAN: start FAILED");
    twai_driver_uninstall();
    return;
  }
  canRunning = true;
}

// Send one frame and wait to hear it come back through the jumper.
bool canSendFrame(uint32_t id, const uint8_t *data, uint8_t length) {
  if (!canRunning) return false;

  twai_message_t frame = {};
  frame.identifier       = id;       // 11-bit "standard" ID
  frame.data_length_code = length;
  frame.self             = 1;        // also receive our own frame
  memcpy(frame.data, data, length);

  if (twai_transmit(&frame, pdMS_TO_TICKS(10)) != ESP_OK) return false;

  twai_message_t echo;
  return twai_receive(&echo, pdMS_TO_TICKS(10)) == ESP_OK
         && echo.identifier == id;
}

void canSend() {
  bool ok = canSendFrame(CAN_ID_FIXED, CAN_DATA, sizeof(CAN_DATA));

  // second frame: a counter, like a changing sensor value in a car
  uint8_t count[2] = { (uint8_t)(canCounter >> 8),
                       (uint8_t)(canCounter & 0xFF) };
  ok = canSendFrame(CAN_ID_COUNT, count, sizeof(count)) && ok;
  canCounter++;

  if (ok) {
    canSentOk += 2;
  } else {
    // Usually a missing jumper. Start the controller afresh so it
    // keeps trying instead of shutting itself down ("bus-off").
    canProblems++;
    canBegin();
  }
}

// ================================================================
//  LIN  (one-wire car bus; really UART at 19200 with a long low
//        "break" pulse in front of every message)
//
//  Frame = break, sync byte 0x55, protected ID, data, checksum.
// ================================================================

// The ID byte on the wire carries two parity bits on top of the ID.
uint8_t linProtectedId(uint8_t id) {
  uint8_t b0 = (id >> 0) & 1, b1 = (id >> 1) & 1, b2 = (id >> 2) & 1;
  uint8_t b3 = (id >> 3) & 1, b4 = (id >> 4) & 1, b5 = (id >> 5) & 1;
  uint8_t p0 = b0 ^ b1 ^ b2 ^ b4;
  uint8_t p1 = (uint8_t)(~(b1 ^ b3 ^ b4 ^ b5)) & 1;
  return (uint8_t)((id & 0x3F) | (p0 << 6) | (p1 << 7));
}

// LIN 2.x "enhanced" checksum: add the protected ID and all data
// bytes, wrapping any carry back in, then invert.
uint8_t linChecksum(uint8_t pid, const uint8_t *data, size_t length) {
  uint16_t sum = pid;
  for (size_t i = 0; i < length; i++) {
    sum += data[i];
    if (sum > 0xFF) sum -= 0xFF;
  }
  return (uint8_t)(~sum);
}

void linBegin() {
  Serial1.begin(LIN_BAUD, SERIAL_8N1, PIN_LIN_RX, PIN_LIN_TX);
}

void linSend() {
  uint8_t pid = linProtectedId(LIN_ID);

  // Break: a zero byte at half speed holds the line low for 18 bit
  // times (LIN needs at least 13).
  Serial1.flush();
  Serial1.updateBaudRate(LIN_BAUD / 2);
  Serial1.write((uint8_t)0x00);
  Serial1.flush();
  Serial1.updateBaudRate(LIN_BAUD);

  Serial1.write((uint8_t)0x55);                        // sync
  Serial1.write(pid);                                  // protected ID
  Serial1.write(LIN_DATA, sizeof(LIN_DATA));           // data
  Serial1.write(linChecksum(pid, LIN_DATA, sizeof(LIN_DATA)));
  Serial1.flush();
}

// ================================================================
//  Serial Monitor: status and commands
// ================================================================
void printHelp() {
  Serial.println();
  Serial.println("=========== ESP32 PROTOCOL TRAINER ===========");
  Serial.println("Probe pin    Protocol  Message");
  Serial.println("TX2          UART      HELLO = 48 45 4C 4C 4F");
  Serial.println("D22 + D21    I2C       addr 50 W: C0 FF EE");
  Serial.println("D18 + D23    SPI       DE AD BE EF");
  Serial.println("D27          CAN       ID 123: 11 22 .. 88");
  Serial.println("                       ID 456: counter");
  Serial.println("D33          LIN       ID 10: 12 34, chk 69");
  Serial.println("Jumper needed: D27 to D26 (for CAN)");
  Serial.println();
  Serial.println("Commands (type the letter, press Enter):");
  Serial.println("  h  show this help");
  Serial.println("  u  next UART speed: 9600 > 19200 > 115200");
  Serial.println("  c  next CAN speed:  500k > 250k > 125k");
  Serial.println("  m  mystery CAN speed (work it out on the scope)");
  Serial.println("  r  reveal the mystery CAN speed");
  Serial.println("==============================================");
}

void printStatus() {
  Serial.print("UART ");
  Serial.print(UART_BAUDS[uartBaudIndex]);
  Serial.print(" baud | CAN ");
  if (canMystery) {
    Serial.print("??? kbit/s (mystery)");
  } else {
    Serial.print(CAN_KBITS[canRateIndex]);
    Serial.print(" kbit/s");
  }
  if (canProblems > 0) {
    Serial.print(" - NOT WORKING: check jumper D27 to D26");
  } else {
    Serial.print(" - OK, counter ");
    Serial.print(canCounter);
  }
  Serial.print(" | I2C ");
  Serial.print(i2cAcks > 0 ? "device answered (ACK)"
                           : "no device (NACK, as expected)");
  Serial.println();
  canProblems = 0;
}

void handleCommand(char key) {
  switch (key) {
    case 'h': case 'H': case '?':
      printHelp();
      break;

    case 'u': case 'U':
      uartBaudIndex = (uartBaudIndex + 1) % 3;
      Serial2.flush();
      Serial2.updateBaudRate(UART_BAUDS[uartBaudIndex]);
      Serial.print("UART speed is now ");
      Serial.println(UART_BAUDS[uartBaudIndex]);
      break;

    case 'c': case 'C':
      canMystery = false;
      canRateIndex = (canRateIndex + 1) % 3;
      canBegin();
      Serial.print("CAN speed is now ");
      Serial.print(CAN_KBITS[canRateIndex]);
      Serial.println(" kbit/s");
      break;

    case 'm': case 'M':
      canMystery = true;
      canRateIndex = (int)random(3);
      canBegin();
      Serial.println("CAN speed is now a mystery: 500, 250 or 125.");
      Serial.println("Measure the narrowest pulse on D27:");
      Serial.println("  2 us = 500k   4 us = 250k   8 us = 125k");
      Serial.println("Type r to check your answer.");
      break;

    case 'r': case 'R':
      canMystery = false;
      Serial.print("CAN speed is ");
      Serial.print(CAN_KBITS[canRateIndex]);
      Serial.println(" kbit/s");
      break;

    default:
      break;                    // ignore Enter, spaces, anything else
  }
}

// ================================================================
//  setup() runs once, loop() runs for ever
// ================================================================
void setup() {
  Serial.begin(115200);         // USB link to the Serial Monitor
  pinMode(PIN_LED, OUTPUT);

  uartBegin();
  i2cBegin();
  spiBegin();
  canBegin();
  linBegin();

  delay(500);
  printHelp();
}

void loop() {
  static uint32_t lastSend = 0;

  while (Serial.available() > 0) {
    handleCommand((char)Serial.read());
  }

  if (millis() - lastSend >= REPEAT_MS) {
    lastSend = millis();
    cycles++;

    uartSend();
    i2cSend();
    spiSend();
    canSend();
    linSend();

    // LED: half a second on, half a second off = all is running
    digitalWrite(PIN_LED, (cycles / 5) % 2);

    if (cycles % 10 == 0) printStatus();
  }
}
