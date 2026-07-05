/**
 * @file WriteBaudRate.ino
 * @brief Simple utility to write a new Baud Rate to the sensor.
 *
 * Configured with hardcoded current ID/baud rate parameters.
 */

#include <SDF04D.h>

#define SENSOR_SERIAL Serial1
constexpr int SENSOR_DE_RE_PIN = -1;  // -1 for transceivers with automatic direction control

// Pico-specific custom pins (Ignored on AVR Mega, ESP32, SAMD, Teensy etc.)
constexpr int SENSOR_TX_PIN = 0;
constexpr int SENSOR_RX_PIN = 1;

// Define current connection settings
constexpr uint8_t CURRENT_ID = 1;

// Define the target new Baud Rate to write
// Supported candidates: 9600, 19200, 115200, 230400, 256000 (Note: 460800 is not supported on V3.1)
constexpr uint32_t CURRENT_BAUD = 115200;
constexpr uint32_t NEW_BAUD = 256000;

SDF04D sensor(SENSOR_SERIAL, CURRENT_ID, SENSOR_DE_RE_PIN);

void setup() {
  Serial.begin(115200);  // USB connection to PC (Serial Monitor)
  while (!Serial);       // Wait indefinitely until Serial Monitor is opened
  delay(1000);

#if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350) || defined(ARDUINO_RASPBERRY_PI_PICO)
  SENSOR_SERIAL.setTX(SENSOR_TX_PIN);
  SENSOR_SERIAL.setRX(SENSOR_RX_PIN);
#endif

  SENSOR_SERIAL.begin(CURRENT_BAUD);
  sensor.begin();

  Serial.print("Writing Baud Rate: ");
  Serial.print(CURRENT_BAUD);
  Serial.print(" -> ");
  Serial.print(NEW_BAUD);
  Serial.println(" bps");

  if (sensor.setBaudRate(NEW_BAUD)) {
    Serial.println("[+] Success: Sensor returned ACK. Baud configured successfully.");
  } else {
    Serial.println("[-] Error: Sensor did not reply. Baud change failed.");
  }

  Serial.print("TX: ");
  for (int i = 0; i < sensor.getLastTxLength(); i++) {
    if (sensor.getLastTxBuffer()[i] < 0x10) Serial.print("0");
    Serial.print(sensor.getLastTxBuffer()[i], HEX);
    Serial.print(" ");
  }
  Serial.print("| RX: ");
  for (int i = 0; i < sensor.getLastRxLength(); i++) {
    if (sensor.getLastRxBuffer()[i] < 0x10) Serial.print("0");
    Serial.print(sensor.getLastRxBuffer()[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
}

void loop() {
  // Do nothing
}
