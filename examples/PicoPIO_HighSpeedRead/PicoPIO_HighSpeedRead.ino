/**
 * @file PicoPIO_HighSpeedRead.ino
 * @brief RP2040/RP2350 PIO-driven SoftwareSerial High-Speed 1kHz Reader.
 *
 * Polls the sensor at 1kHz using fixed ID 1 and 256000 bps (no auto-scan)
 * over a SoftwareSerial interface (runs CPU-load free via PIO under the hood).
 * Prints the latest distance at 10Hz and logs statistics once per second:
 *   1. Sampling Rate (Hz) - Successful Modbus responses received.
 *   2. Distance Value Change Rate (Hz) - Physical value updates when the sensor is moved.
 */

#if !defined(ARDUINO_ARCH_RP2040) && !defined(ARDUINO_ARCH_RP2350)
#error "This PIO example is only supported on Raspberry Pi Pico (RP2040/RP2350) microcontrollers."
#endif

#include <SoftwareSerial.h>
#include <DTOFLaserSensor_RS485.h>

constexpr int SENSOR_TX_PIN = 0;
constexpr int SENSOR_RX_PIN = 1;
constexpr int SENSOR_DE_RE_PIN = -1;  // -1 for transceivers with automatic direction control

// Configuration for 1kHz operations (Must be 230400 or 256000 bps)
constexpr uint8_t SENSOR_ID = 1;
constexpr uint32_t SENSOR_BAUD = 256000;

// Initialize SerialPIO (which runs CPU-load free via PIO under the hood)
SerialPIO pioSerial(SENSOR_TX_PIN, SENSOR_RX_PIN);

// Initialize Lidar driver pointing to the PIO serial interface
DTOFLaserSensor sensor(pioSerial, SENSOR_ID, SENSOR_DE_RE_PIN);

// Timing variables for 1kHz polling (microsecond resolution)
uint32_t lastRequestMicros = 0;
constexpr uint32_t intervalMicros = 1000;  // 1000us = 1ms (1kHz)

// Statistics trackers
uint32_t successfulPackets = 0;
uint32_t valueChanges = 0;
uint32_t lastStatsMillis = 0;
uint32_t lastPrintMillis = 0;

uint16_t latestDistance = 0;
uint16_t previousDistance = 0;
bool hasNewData = false;

void setup() {
  Serial.begin(115200);                // USB connection to PC (Serial Monitor)
  while (!Serial && millis() < 3000);  // Wait up to 3s for Serial Monitor

  Serial.println("\n--- DTOF Laser Distance Sensor 1kHz High-Speed Reader (PIO/Stream) ---");

  // Initialize PIO-driven software serial port
  pioSerial.begin(SENSOR_BAUD);
  sensor.begin(SENSOR_BAUD);

  Serial.println("System Ready. Starting 1kHz loop.");
  lastRequestMicros = micros();
  lastStatsMillis = millis();
  lastPrintMillis = millis();
}

void loop() {
  uint32_t currentMicros = micros();

  // 1. Periodically send a distance request every 1ms
  if (currentMicros - lastRequestMicros >= intervalMicros) {
    lastRequestMicros += intervalMicros;
    sensor.requestDistance();  // Non-blocking write
  }

  // 2. Poll serial buffer for incoming response frame
  uint16_t dist = 0;
  DTOFLaserSensor::State state = sensor.getDistanceProcess(dist);  // Non-blocking read

  if (state == DTOFLaserSensor::STATE_SUCCESS) {
    successfulPackets++;

    // Count physical data changes (ignore transitions to/from out-of-range 65535)
    if (dist != previousDistance && dist != 0xFFFF && previousDistance != 0xFFFF) {
      valueChanges++;
    }
    previousDistance = dist;
    latestDistance = dist;
    hasNewData = true;
  }

  // 3. Print latest distance to PC at 10Hz to avoid USB Serial congestion
  uint32_t currentMillis = millis();
  if (currentMillis - lastPrintMillis >= 100) {
    lastPrintMillis = currentMillis;
    if (hasNewData) {
      if (latestDistance == 0xFFFF) {
        Serial.println("Distance: Out of range (65535)");
      } else {
        Serial.print("Distance: ");
        Serial.print(latestDistance);
        Serial.println(" mm");
      }
      hasNewData = false;
    }
  }

  // 4. Calculate and log actual loop statistics once per second
  if (currentMillis - lastStatsMillis >= 1000) {
    uint32_t elapsed = currentMillis - lastStatsMillis;
    float samplingHz = (successfulPackets * 1000.0) / elapsed;
    float dataChangeHz = (valueChanges * 1000.0) / elapsed;

    Serial.print(">> [STATS] Sampling Rate: ");
    Serial.print(samplingHz, 1);
    Serial.print(" Hz | Distance Value Change Rate: ");
    Serial.print(dataChangeHz, 1);
    Serial.println(" Hz");
    Serial.println();

    successfulPackets = 0;
    valueChanges = 0;
    lastStatsMillis = currentMillis;
  }
}
