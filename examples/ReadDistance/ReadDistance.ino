/**
 * @file ReadDistance.ino
 * @brief Simple 10Hz polling example using factory defaults.
 *
 * Reads distance measurements at 10Hz using fixed ID 1 and 115200 bps (no auto-scan).
 */

#include <DTOFLaserSensor_RS485.h>

#define SENSOR_SERIAL Serial1
constexpr int SENSOR_DE_RE_PIN = -1;  // -1 for transceivers with automatic direction control

// Pico-specific custom pins (Ignored on AVR Mega, ESP32, SAMD, Teensy etc.)
constexpr int SENSOR_TX_PIN = 0;
constexpr int SENSOR_RX_PIN = 1;

// Factory defaults
constexpr uint8_t SENSOR_ID = 1;
constexpr uint32_t SENSOR_BAUD = 115200;

DTOFLaserSensor sensor(SENSOR_SERIAL, SENSOR_ID, SENSOR_DE_RE_PIN);

void setup() {
  Serial.begin(115200);  // USB connection to PC (Serial Monitor)
  while (!Serial && millis() < 3000);

  Serial.println("\n--- DTOF Laser Distance Sensor 10Hz Distance Reader ---");

#if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350) || defined(ARDUINO_RASPBERRY_PI_PICO)
  SENSOR_SERIAL.setTX(SENSOR_TX_PIN);
  SENSOR_SERIAL.setRX(SENSOR_RX_PIN);
#endif

  SENSOR_SERIAL.begin(SENSOR_BAUD);
  sensor.begin(SENSOR_BAUD);

  Serial.println("System Ready. Starting loop.");
}

void loop() {
  int32_t dist = sensor.readDistanceBlocking(200);  // Read distance blocking style (200ms timeout)
  if (dist == -1) {
    Serial.println("Error: Timeout / No response");
  } else if (dist == 65535) {
    Serial.println("Distance: Out of range (65535 mm)");
  } else {
    Serial.print("Distance: ");
    Serial.print(dist);
    Serial.println(" mm");
  }

  delay(100);  // 10Hz polling (100ms interval)
}
