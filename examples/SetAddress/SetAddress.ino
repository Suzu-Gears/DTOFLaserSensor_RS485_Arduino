/**
 * @file SetAddress.ino
 * @brief SDF-04D Laser Distance Sensor (RS485) Address Configurator
 *
 * Target Hardware: Raspberry Pi Pico (RP2040/RP2350)
 * Interface: Waveshare Pico-2CH-RS485
 *
 * IMPORTANT: Connect only ONE sensor at a time to the bus when changing settings!
 *
 * This utility:
 * 1. Scans for the connected sensor at 115200 and 230400 bps (testing addresses 1 to 5).
 * 2. Writes a new slave address using a Modbus broadcast write (Slave Address 0x00)
 *    to Register 0x0002.
 * 3. Prompts you to power cycle the sensor to apply the change.
 * 4. Verifies the connection at the new slave address.
 */

#include <SDF04D.h>

// --- Target Configuration ---
#define NEW_SLAVE_ADDRESS 1  // Change this to the address you want to set (1 to 247)

#define RS485_SERIAL Serial1
#define RS485_TX_PIN 0
#define RS485_RX_PIN 1
#define RS485_DE_RE_PIN -1  // Auto flow control on Waveshare board

SDF04D sensor(RS485_SERIAL, RS485_DE_RE_PIN, 0x01);

uint16_t calculateLocalCRC(const uint8_t *data, uint16_t length) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

void printHex(const char *label, const uint8_t *buf, uint8_t len) {
  Serial.print(label);
  for (uint8_t i = 0; i < len; i++) {
    if (buf[i] < 0x10) Serial.print("0");
    Serial.print(buf[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
}

bool detectSensor(uint32_t baud, uint8_t &foundAddr) {
  RS485_SERIAL.begin(baud);
  delay(50);

  // Try addresses 1 to 5
  for (uint8_t addr = 1; addr <= 5; addr++) {
    while (RS485_SERIAL.available() > 0) {
      RS485_SERIAL.read();
    }

    // Read Register 0x0004 (Version) using FC 0x03
    uint8_t frame[8] = { addr, 0x03, 0x00, 0x04, 0x00, 0x01, 0, 0 };
    uint16_t crc = calculateLocalCRC(frame, 6);
    frame[6] = crc & 0xFF;
    frame[7] = (crc >> 8) & 0xFF;

    RS485_SERIAL.write(frame, 8);
    RS485_SERIAL.flush();

    uint32_t startTime = millis();
    uint8_t rxBuf[16];
    uint8_t rxIdx = 0;
    while (millis() - startTime < 60) {
      while (RS485_SERIAL.available() > 0 && rxIdx < sizeof(rxBuf)) {
        rxBuf[rxIdx++] = RS485_SERIAL.read();
      }
      delay(1);
    }

    if (rxIdx >= 7 && rxBuf[0] == addr && rxBuf[1] == 0x03 && rxBuf[2] == 0x02) {
      uint16_t calcCrc = calculateLocalCRC(rxBuf, 5);
      uint16_t recvCrc = rxBuf[5] | (rxBuf[6] << 8);
      if (calcCrc == recvCrc) {
        foundAddr = addr;
        return true;
      }
    }
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    // Wait for USB Serial connection
  }
  Serial.println("\n--- Siman SDF-04D Address Configurator ---");

  if (NEW_SLAVE_ADDRESS < 1 || NEW_SLAVE_ADDRESS > 247) {
    Serial.println("[ERROR] Invalid target slave address! Must be between 1 and 247.");
    while (1) {
      delay(1000);
    }
  }

  RS485_SERIAL.setTX(RS485_TX_PIN);
  RS485_SERIAL.setRX(RS485_RX_PIN);
  sensor.begin();

  uint32_t bauds[] = { 230400, 115200, 9600 };
  uint32_t activeBaud = 0;
  uint8_t currentAddr = 0;
  bool detected = false;

  // Step 1: Detect connected sensor address and baudrate
  Serial.println("Step 1: Detecting connected sensor...");
  for (int i = 0; i < 3; i++) {
    Serial.print("  Scanning at ");
    Serial.print(bauds[i]);
    Serial.println(" bps...");
    if (detectSensor(bauds[i], currentAddr)) {
      activeBaud = bauds[i];
      detected = true;
      Serial.print("  -> Sensor Detected! Address: ");
      Serial.print(currentAddr);
      Serial.print(", Baudrate: ");
      Serial.print(activeBaud);
      Serial.println(" bps.");
      break;
    }
    delay(100);
  }

  if (!detected) {
    Serial.println("\n[ERROR] Sensor not detected at 115200, 230400, or 9600 bps.");
    Serial.println("Please check wiring and verify the sensor's LED indicator is active.");
    while (1) {
      delay(1000);
    }
  }

  // Step 2: Send address change command via broadcast 0x00 to Register 0x0002
  Serial.println("\nStep 2: Sending address configuration command...");

  uint8_t writeFrame[8];
  writeFrame[0] = 0x00;  // Broadcast address
  writeFrame[1] = 0x06;  // Write Single Register
  writeFrame[2] = 0x00;
  writeFrame[3] = 0x02;  // Register 0x0002 (Slave Address on V3.1)
  writeFrame[4] = 0x00;
  writeFrame[5] = NEW_SLAVE_ADDRESS;

  uint16_t crc = calculateLocalCRC(writeFrame, 6);
  writeFrame[6] = crc & 0xFF;
  writeFrame[7] = (crc >> 8) & 0xFF;

  printHex("  Writing to Register 0x0002... Sent: ", writeFrame, 8);
  RS485_SERIAL.write(writeFrame, 8);
  RS485_SERIAL.flush();
  delay(200);

  // Step 3: Power cycle instruction
  Serial.println("\n==================================================");
  Serial.println("[ACTION REQUIRED] PLEASE POWER CYCLE THE SENSOR NOW!");
  Serial.println("  1. Disconnect the 12V power from the sensor.");
  Serial.println("  2. Wait 3 seconds.");
  Serial.println("  3. Reconnect the 12V power to the sensor.");
  Serial.println("==================================================\n");

  Serial.println("Waiting 10 seconds before verifying...");
  for (int i = 10; i > 0; i--) {
    Serial.print(i);
    Serial.print("... ");
    delay(1000);
  }
  Serial.println("0!");

  // Step 4: Verification
  Serial.print("\nStep 3: Verifying connection at the new address (");
  Serial.print(NEW_SLAVE_ADDRESS);
  Serial.println(")...");

  RS485_SERIAL.begin(activeBaud);
  delay(100);

  // Read register 0x0004 (Version) using the new address
  uint8_t readFrame[8] = { NEW_SLAVE_ADDRESS, 0x03, 0x00, 0x04, 0x00, 0x01, 0, 0 };
  crc = calculateLocalCRC(readFrame, 6);
  readFrame[6] = crc & 0xFF;
  readFrame[7] = (crc >> 8) & 0xFF;

  while (RS485_SERIAL.available() > 0) {
    RS485_SERIAL.read();
  }
  RS485_SERIAL.write(readFrame, 8);
  RS485_SERIAL.flush();

  uint32_t startTime = millis();
  uint8_t rxBuf[16];
  uint8_t rxIdx = 0;
  while (millis() - startTime < 300) {
    while (RS485_SERIAL.available() > 0 && rxIdx < sizeof(rxBuf)) {
      rxBuf[rxIdx++] = RS485_SERIAL.read();
    }
    delay(1);
  }

  if (rxIdx >= 7 && rxBuf[0] == NEW_SLAVE_ADDRESS && rxBuf[1] == 0x03 && rxBuf[2] == 0x02) {
    uint16_t calcCrc = calculateLocalCRC(rxBuf, 5);
    uint16_t recvCrc = rxBuf[5] | (rxBuf[6] << 8);
    if (calcCrc == recvCrc) {
      Serial.println("\n[SUCCESS] Address successfully changed and verified!");
      Serial.print("  Sensor Address is now set to: ");
      Serial.println(NEW_SLAVE_ADDRESS);
      Serial.println("You can now connect this sensor to your daisy-chain network.");
      while (1) {
        delay(1000);
      }
    }
  }

  Serial.println("\n[ERROR] Verification failed. Sensor did not respond at the new address.");
  Serial.println("Please check power connections and retry.");
}

void loop() {
  // Do nothing
}
