/**
 * @file WriteAddress.ino
 * @brief Simple utility to write a new Modbus Slave ID (Address) to the sensor.
 *
 * Configured with hardcoded current ID/baud rate parameters.
 */

#include <DTOFLaserSensor_RS485.h>

#define SENSOR_SERIAL Serial1
constexpr int SENSOR_DE_RE_PIN = -1;  // -1 for transceivers with automatic direction control

// Pico-specific custom pins (Ignored on AVR Mega, ESP32, SAMD, Teensy etc.)
constexpr int SENSOR_TX_PIN = 0;
constexpr int SENSOR_RX_PIN = 1;

// Define current connection settings
constexpr uint32_t CURRENT_BAUD = 115200;

// Define the target new Slave ID to write (1 to 247)
constexpr uint8_t CURRENT_ID = 1;
constexpr uint8_t NEW_ID = 5;

DTOFLaserSensor sensor(SENSOR_SERIAL, CURRENT_ID, SENSOR_DE_RE_PIN);

void setup() {
  Serial.begin(115200);  // USB connection to PC (Serial Monitor)
  while (!Serial && millis() < 3000);  // Wait up to 3s for Serial Monitor
  delay(1000);

#if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350) || defined(ARDUINO_RASPBERRY_PI_PICO)
  SENSOR_SERIAL.setTX(SENSOR_TX_PIN);
  SENSOR_SERIAL.setRX(SENSOR_RX_PIN);
#endif

  SENSOR_SERIAL.begin(CURRENT_BAUD);
  sensor.begin(CURRENT_BAUD);

  Serial.print("Writing Slave Address ID: ");
  Serial.print(CURRENT_ID);
  Serial.print(" -> ");
  Serial.println(NEW_ID);

  if (sensor.setSlaveAddress(NEW_ID)) {
    Serial.println("[+] Success: Sensor returned ACK. Address changed successfully.");
  } else {
    Serial.println("[-] Error: Sensor did not reply. Address change failed.");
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
