// Host-side unit tests for DTOFLaserSensor_RS485.h (CRC, frame parser, and sync I/O flows).
// Build:  g++ -std=c++11 -Wall -Wextra -I arduino_stub -I ../../src test_protocol.cpp -o test_protocol
// Run:    ./test_protocol   (exit code 0 = all passed)
#include <Arduino.h>
#include <DTOFLaserSensor_RS485.h>

#include <cstdio>
#include <cstring>

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    g_checks++;                                                            \
    if (!(cond)) {                                                         \
      g_failures++;                                                        \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
    }                                                                      \
  } while (0)

// ---------------------------------------------------------------------------
// CRC-16 (values cross-checked against BT08M-RS485 Spec V3.0 quick test)
// ---------------------------------------------------------------------------
static void testCRC() {
  // Manual quick test frame: 01 04 00 00 00 01 -> CRC 0xCA31 (sent as 31 CA)
  const uint8_t req[] = { 0x01, 0x04, 0x00, 0x00, 0x00, 0x01 };
  CHECK(DTOFLaserSensor::calculateCRC(req, 6) == 0xCA31);

  const uint8_t resp[] = { 0x01, 0x04, 0x02, 0x03, 0xE8 };
  CHECK(DTOFLaserSensor::calculateCRC(resp, 5) == 0x8EB9);  // sent as B9 8E

  const uint8_t full[] = { 0x01, 0x04, 0x02, 0x03, 0xE8, 0xB9, 0x8E };
  CHECK(DTOFLaserSensor::verifyCRC(full, 5));

  uint8_t corrupted[7];
  std::memcpy(corrupted, full, 7);
  corrupted[3] ^= 0x01;
  CHECK(!DTOFLaserSensor::verifyCRC(corrupted, 5));
}

// ---------------------------------------------------------------------------
// tryParseFrame
// ---------------------------------------------------------------------------
static void testParseCleanReadResponse() {
  uint8_t buf[32] = { 0x01, 0x04, 0x02, 0x03, 0xE8, 0xB9, 0x8E };
  uint8_t len = 7;
  uint8_t data[2] = { 0, 0 };
  CHECK(DTOFLaserSensor::tryParseFrame(buf, len, 0x01, 0x04, 2, data) == DTOFLaserSensor::PARSE_OK);
  CHECK(data[0] == 0x03 && data[1] == 0xE8);
  CHECK(len == 0);  // frame fully consumed
}

static void testParseLeadingGarbage() {
  uint8_t buf[32] = { 0xAA, 0x55, 0x01, /* frame: */ 0x01, 0x04, 0x02, 0x03, 0xE8, 0xB9, 0x8E };
  uint8_t len = 10;
  uint8_t data[2];
  CHECK(DTOFLaserSensor::tryParseFrame(buf, len, 0x01, 0x04, 2, data) == DTOFLaserSensor::PARSE_OK);
  CHECK(data[0] == 0x03 && data[1] == 0xE8);
}

static void testParseEchoThenResponse() {
  // Residual TX echo (a valid-looking prefix: addr+FC match, CRC of the
  // response-shaped window fails) followed by the real response.
  uint8_t buf[32] = {
    0x01, 0x04, 0x00, 0x00, 0x00, 0x01, 0x31, 0xCA,  // echo of the request
    0x01, 0x04, 0x02, 0x03, 0xE8, 0xB9, 0x8E          // real response
  };
  uint8_t len = 15;
  uint8_t data[2];
  CHECK(DTOFLaserSensor::tryParseFrame(buf, len, 0x01, 0x04, 2, data) == DTOFLaserSensor::PARSE_OK);
  CHECK(data[0] == 0x03 && data[1] == 0xE8);
}

static void testParseNeedMoreOnPartial() {
  uint8_t buf[32] = { 0x01, 0x04, 0x02, 0x03 };
  uint8_t len = 4;
  uint8_t data[2];
  CHECK(DTOFLaserSensor::tryParseFrame(buf, len, 0x01, 0x04, 2, data) == DTOFLaserSensor::PARSE_NEED_MORE);
  CHECK(len == 4);  // nothing consumed while waiting for more bytes
}

static void testParseException() {
  // 01 84 02 + CRC (C2 C1)
  uint8_t buf[32] = { 0x01, 0x84, 0x02, 0xC2, 0xC1 };
  uint8_t len = 5;
  uint8_t data[2];
  CHECK(DTOFLaserSensor::tryParseFrame(buf, len, 0x01, 0x04, 2, data) == DTOFLaserSensor::PARSE_EXCEPTION);
  CHECK(len == 0);
}

static void testParseWriteAck() {
  // Write ACK echoes the request: 01 06 00 02 00 05 E8 09
  uint8_t buf[32] = { 0x01, 0x06, 0x00, 0x02, 0x00, 0x05, 0xE8, 0x09 };
  uint8_t len = 8;
  uint8_t data[2];
  CHECK(DTOFLaserSensor::tryParseFrame(buf, len, 0x01, 0x06, 2, data) == DTOFLaserSensor::PARSE_OK);
  CHECK(data[0] == 0x00 && data[1] == 0x05);  // written value extracted
}

static void testParseCorruptedThenValid() {
  // A CRC-corrupted frame followed by a valid one: parser must resync.
  uint8_t buf[32] = {
    0x01, 0x04, 0x02, 0x03, 0xE8, 0x00, 0x00,        // corrupted CRC
    0x01, 0x04, 0x02, 0x01, 0xF4, 0xB9, 0x27          // valid: 500mm
  };
  uint8_t len = 14;
  uint8_t data[2];
  CHECK(DTOFLaserSensor::tryParseFrame(buf, len, 0x01, 0x04, 2, data) == DTOFLaserSensor::PARSE_OK);
  CHECK(data[0] == 0x01 && data[1] == 0xF4);
}

static void testParseWrongAddressIgnored() {
  // Frame from a different slave must not be accepted.
  uint8_t buf[32] = { 0x02, 0x04, 0x02, 0x03, 0xE8, 0xFD, 0x8E };
  uint8_t len = 7;
  uint8_t data[2];
  CHECK(DTOFLaserSensor::tryParseFrame(buf, len, 0x01, 0x04, 2, data) == DTOFLaserSensor::PARSE_NEED_MORE);
  CHECK(len == 0);  // all bytes discarded as noise
}

// ---------------------------------------------------------------------------
// Synchronous flows through FakeStream
// ---------------------------------------------------------------------------
static void testBlockingReadSuccess() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);
  fs.armResponse({ 0x01, 0x04, 0x02, 0x03, 0xE8, 0xB9, 0x8E });

  int32_t dist = sensor.readDistanceBlocking(200);
  CHECK(dist == 1000);
  // Request frame on the wire must match the manual's quick test
  const uint8_t expectedTx[] = { 0x01, 0x04, 0x00, 0x00, 0x00, 0x01, 0x31, 0xCA };
  CHECK(fs.tx.size() == 8 && std::memcmp(fs.tx.data(), expectedTx, 8) == 0);
}

static void testBlockingReadTimeout() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);
  // no response armed
  CHECK(sensor.readDistanceBlocking(50) == -1);
}

static void testBlockingReadWithEcho() {
  FakeStream fs;
  fs.echoEnabled = true;  // transceiver echoes our own TX back
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);
  fs.armResponse({ 0x01, 0x04, 0x02, 0x03, 0xE8, 0xB9, 0x8E });

  CHECK(sensor.readDistanceBlocking(200) == 1000);
}

static void testExceptionResponseFails() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);
  fs.armResponse({ 0x01, 0x84, 0x02, 0xC2, 0xC1 });
  CHECK(sensor.readDistanceBlocking(200) == -1);
}

static void testSetSlaveAddressUpdatesCache() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);
  fs.armResponse({ 0x01, 0x06, 0x00, 0x02, 0x00, 0x05, 0xE8, 0x09 });

  CHECK(sensor.setSlaveAddress(5));
  CHECK(sensor.getSlaveAddress() == 5);
  // Range validation must reject without touching the bus
  size_t txBefore = fs.tx.size();
  CHECK(!sensor.setSlaveAddress(0));
  CHECK(!sensor.setSlaveAddress(248));
  CHECK(fs.tx.size() == txBefore);
}

static void testSetTargetAddressIsLocalOnly() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);

  CHECK(sensor.setTargetAddress(7));
  CHECK(sensor.getSlaveAddress() == 7);
  CHECK(fs.tx.empty());  // no bus traffic at all
  CHECK(sensor.setTargetAddress(DTOFLaserSensor::ADDR_BROADCAST));
  CHECK(!sensor.setTargetAddress(0));
  CHECK(!sensor.setTargetAddress(250));
}

static void testBroadcastAddressRead() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, DTOFLaserSensor::ADDR_BROADCAST);
  sensor.begin(115200);
  fs.armResponse({ 0xFF, 0x03, 0x02, 0x00, 0x05, 0x51, 0x93 });  // addr=5

  int16_t addr = sensor.readSlaveAddressBroadcast();
  CHECK(addr == 5);
  CHECK(sensor.getSlaveAddress() == 5);  // cache synced
  // Broadcast request must go to 0xFF with FC03 on register 0x0002
  CHECK(fs.tx.size() == 8 && fs.tx[0] == 0xFF && fs.tx[1] == 0x03 && fs.tx[3] == 0x02);
}

static void testSerialNumberRead() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);
  // SN = 0x71FA56155001 (manual example), 6 bytes, byte count 0x06
  fs.armResponse({ 0x01, 0x03, 0x06, 0x71, 0xFA, 0x56, 0x15, 0x50, 0x01, 0x0E, 0x0C });

  int64_t sn = sensor.readSerialNumber();
  CHECK(sn == 0x71FA56155001LL);
  // Request must ask for 3 registers starting at 0x0005
  CHECK(fs.tx.size() == 8 && fs.tx[3] == 0x05 && fs.tx[5] == 0x03);
}

static void testReadModuleInfoKeepsOutputsOnFailure() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);
  uint16_t version = 0xBEEF;
  int64_t sn = 42;
  CHECK(!sensor.readModuleInfo(version, sn));  // no response -> failure
  CHECK(version == 0xBEEF && sn == 42);        // outputs untouched
}

// ---------------------------------------------------------------------------
// Asynchronous flow
// ---------------------------------------------------------------------------
static void testAsyncDistanceRead() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);
  fs.armResponse({ 0x01, 0x04, 0x02, 0x03, 0xE8, 0xB9, 0x8E });

  sensor.requestDistance();
  uint16_t dist = 0;
  DTOFLaserSensor::State st = DTOFLaserSensor::STATE_WAITING;
  for (int i = 0; i < 100 && st == DTOFLaserSensor::STATE_WAITING; i++) {
    st = sensor.getDistanceProcess(dist);
    delay(1);
  }
  CHECK(st == DTOFLaserSensor::STATE_SUCCESS);
  CHECK(dist == 1000);
  CHECK(sensor.getLastResult() == DTOFLaserSensor::STATE_SUCCESS);
  // Consume-once: subsequent polls report IDLE
  CHECK(sensor.getDistanceProcess(dist) == DTOFLaserSensor::STATE_IDLE);
}

static void testAsyncTimeout() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);
  sensor.setTimeout(30);

  sensor.requestDistance();
  uint16_t dist = 0;
  DTOFLaserSensor::State st = DTOFLaserSensor::STATE_WAITING;
  for (int i = 0; i < 100 && st == DTOFLaserSensor::STATE_WAITING; i++) {
    st = sensor.getDistanceProcess(dist);
    delay(1);
  }
  CHECK(st == DTOFLaserSensor::STATE_TIMEOUT);
  CHECK(sensor.getLastResult() == DTOFLaserSensor::STATE_TIMEOUT);
}

// ---------------------------------------------------------------------------
// Baud rate validation
// ---------------------------------------------------------------------------
static void testBaudRateValidation() {
  FakeStream fs;
  DTOFLaserSensor sensor(fs, 0x01);
  sensor.begin(115200);

  // Invalid values must be rejected without touching the bus
  CHECK(!sensor.setBaudRate(static_cast<uint32_t>(115250)));
  CHECK(!sensor.setBaudRate(static_cast<uint32_t>(460800)));  // ignored by real hardware
  CHECK(!sensor.setBaudRate(static_cast<uint32_t>(0)));
  CHECK(!sensor.setBaudRate(static_cast<uint32_t>(7000000)));
  CHECK(fs.tx.empty());

  // Valid value goes through (ACK: 01 06 00 01 09 00 + CRC)
  const uint8_t ack[] = { 0x01, 0x06, 0x00, 0x01, 0x09, 0x00 };
  uint16_t crc = DTOFLaserSensor::calculateCRC(ack, 6);
  fs.armResponse({ 0x01, 0x06, 0x00, 0x01, 0x09, 0x00,
                   static_cast<uint8_t>(crc & 0xFF), static_cast<uint8_t>(crc >> 8) });
  CHECK(sensor.setBaudRate(static_cast<uint32_t>(230400)));
  CHECK(sensor.getCurrentBaudRate() == 230400);
}

int main() {
  testCRC();
  testParseCleanReadResponse();
  testParseLeadingGarbage();
  testParseEchoThenResponse();
  testParseNeedMoreOnPartial();
  testParseException();
  testParseWriteAck();
  testParseCorruptedThenValid();
  testParseWrongAddressIgnored();
  testBlockingReadSuccess();
  testBlockingReadTimeout();
  testBlockingReadWithEcho();
  testExceptionResponseFails();
  testSetSlaveAddressUpdatesCache();
  testSetTargetAddressIsLocalOnly();
  testBroadcastAddressRead();
  testSerialNumberRead();
  testReadModuleInfoKeepsOutputsOnFailure();
  testAsyncDistanceRead();
  testAsyncTimeout();
  testBaudRateValidation();

  std::printf("%d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
