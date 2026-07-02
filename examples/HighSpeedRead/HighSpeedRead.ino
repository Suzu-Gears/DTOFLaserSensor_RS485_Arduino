/**
 * @file HighSpeedRead.ino
 * @brief SDF-04D Laser Distance Sensor (RS485) 1kHz High-Speed Reading with Value Change Rate
 *
 * Target Hardware: Raspberry Pi Pico (RP2040/RP2350)
 * Interface: Waveshare Pico-2CH-RS485
 *
 * This sketch reads the sensor at 1kHz (230400 bps) and calculates:
 * 1. Sampling Rate (Hz): Number of successful Modbus responses received per second.
 * 2. Distance Change Rate (Hz): Number of times the measured distance value actually
 *    changed per second. This reveals the sensor's physical internal update rate when moved.
 */

#include <SDF04D.h>

// --- Configuration ---
// Using Channel 0 (GP0/GP1) -> Serial1
#define RS485_SERIAL Serial1
#define RS485_TX_PIN 0
#define RS485_RX_PIN 1
#define RS485_DE_RE_PIN -1  // Auto flow control on Waveshare board
#define SENSOR_ADDRESS 0x01
#define BAUD_RATE 230400  // High-speed baud rate

SDF04D sensor(RS485_SERIAL, RS485_DE_RE_PIN, SENSOR_ADDRESS);

// Timing variables for 1kHz loop (microsecond resolution)
uint32_t lastRequestMicros = 0;
const uint32_t intervalMicros = 1000;  // 1000us = 1ms (1kHz)

// Statistics variables
uint32_t hzCounter = 0;
uint32_t valueChangeCounter = 0;  // Counter for physical value updates
uint32_t lastStatsMillis = 0;
uint32_t lastPrintMillis = 0;

uint16_t latestDistance = 0;
uint16_t previousDistance = 0;  // Tracks the previous distance value
bool hasNewData = false;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    // Wait for USB Serial
  }
  Serial.println("\n--- Siman SDF-04D 1kHz High-Speed & Value Change Demo (230400 bps) ---");

  // Configure UART pins for RP2040/RP2350
  RS485_SERIAL.setTX(RS485_TX_PIN);
  RS485_SERIAL.setRX(RS485_RX_PIN);
  RS485_SERIAL.begin(BAUD_RATE);

  sensor.begin();

  // Verify connection by reading version and serial number
  uint16_t version = 0;
  uint32_t serialNum = 0;
  Serial.print("Connecting to sensor at ");
  Serial.print(BAUD_RATE);
  Serial.println(" bps...");

  if (sensor.readModuleInfo(version, serialNum)) {
    Serial.println("Sensor Connected Successfully!");
    Serial.print("  Software Version: V");
    Serial.print((version >> 8) & 0xFF);
    Serial.print(".");
    Serial.println(version & 0xFF, HEX);
    Serial.print("  Serial Number: ");
    Serial.println(serialNum);
  } else {
    Serial.println("\n[ERROR] Failed to connect to sensor.");
    Serial.println("Please run the Broadcast Configuration Test first if needed.");
    while (1) {
      delay(1000);
    }
  }

  Serial.println("\nStarting 1kHz measurement loop...");
  Serial.println("Move the sensor quickly to observe the Distance Change Rate (Hz)!");
  lastRequestMicros = micros();
  lastStatsMillis = millis();
  lastPrintMillis = millis();
}

void loop() {
  uint32_t currentMicros = micros();

  // 1. Send distance request every 1000 microseconds (1kHz)
  if (currentMicros - lastRequestMicros >= intervalMicros) {
    lastRequestMicros += intervalMicros;
    sensor.requestDistance();
  }

  // 2. Poll serial port for incoming response
  uint16_t dist = 0;
  SDF04D::State state = sensor.getDistanceProcess(dist);

  if (state == SDF04D::STATE_SUCCESS) {
    hzCounter++;

    // Count a value change only if the distance value actually changes
    // We ignore transitions to/from out-of-range (0xFFFF) for cleaner statistics
    if (dist != previousDistance && dist != 0xFFFF && previousDistance != 0xFFFF) {
      valueChangeCounter++;
    }
    previousDistance = dist;
    latestDistance = dist;
    hasNewData = true;
  }

  // 3. Print latest distance at 10Hz (every 100ms) to avoid USB Serial congestion
  uint32_t currentMillis = millis();
  if (currentMillis - lastPrintMillis >= 100) {
    lastPrintMillis = currentMillis;
    if (hasNewData) {
      if (latestDistance == 0xFFFF) {
        Serial.println("Distance: Out of range (0xFFFF)");
      } else {
        Serial.print("Distance: ");
        Serial.print(latestDistance);
        Serial.println(" mm");
      }
      hasNewData = false;
    }
  }

  // 4. Calculate and print actual loop statistics every 1 second (1000ms)
  if (currentMillis - lastStatsMillis >= 1000) {
    uint32_t elapsed = currentMillis - lastStatsMillis;
    float actualHz = (hzCounter * 1000.0) / elapsed;
    float changeHz = (valueChangeCounter * 1000.0) / elapsed;

    Serial.print(">> [STATS] Sampling Rate: ");
    Serial.print(actualHz, 1);
    Serial.print(" Hz | Distance Change Rate: ");
    Serial.print(changeHz, 1);
    Serial.println(" Hz");

    hzCounter = 0;
    valueChangeCounter = 0;
    lastStatsMillis = currentMillis;
  }
}
