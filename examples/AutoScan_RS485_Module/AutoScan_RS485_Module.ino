/**
 * @file AutoScan_RS485_Module.ino
 * @brief Scans the connected Laser Distance Sensor to find its active baud rate and Slave ID.
 *
 * Designed to work on any HardwareSerial compatible MCU with a standard RS485 module (DI, DE, RE, RO pins).
 * Cycles through all supported baud rates on a 1:1 connection using 0xFF Broadcast.
 * 
 * [一般的なRS485モジュールの配線 (DI, DE, RE, RO)]
 * - RS485モジュール DI ピン -> Arduino TX ピン (Serial1用)
 * - RS485モジュール RO ピン -> Arduino RX ピン (Serial1用)
 * - RS485モジュール DE ピン と RE ピン -> ショートして、Arduino デジタルピン 2 に接続
 * - RS485モジュール VCC -> Arduino 5V または 3.3V
 * - RS485モジュール GND -> Arduino GND
 */

#include <DTOFLaserSensor_RS485.h>

#define SENSOR_SERIAL Serial1

// RS485モジュールのDEとREピンを一緒に繋ぎ、Arduinoのデジタルピン2に接続します。
constexpr int SENSOR_DE_RE_PIN = 2; 

// Pico-specific custom pins (Ignored on AVR Mega, ESP32, SAMD, Teensy etc.)
constexpr int SENSOR_TX_PIN = 0;
constexpr int SENSOR_RX_PIN = 1;

// Initialize with the broadcast target address, specifying the DE/RE pin
DTOFLaserSensor sensor(SENSOR_SERIAL, DTOFLaserSensor::ADDR_BROADCAST, SENSOR_DE_RE_PIN);

void setup() {
  Serial.begin(115200);                // USB connection to PC (Serial Monitor)
  while (!Serial && millis() < 3000);  // Wait up to 3s for Serial Monitor
  
  Serial.println("\n--- DTOF Laser Distance Sensor Speed & ID Auto-Scan (RS485 Module) ---");

#if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350) || defined(ARDUINO_RASPBERRY_PI_PICO)
  SENSOR_SERIAL.setTX(SENSOR_TX_PIN);
  SENSOR_SERIAL.setRX(SENSOR_RX_PIN);
#endif

  sensor.begin();

  const uint32_t scanBauds[] = {9600, 19200, 38400, 57600, 115200, 230400, 256000};
  bool found = false;

  for (int i = 0; i < 7; i++) {
    uint32_t b = scanBauds[i];
    Serial.print("Scanning at "); Serial.print(b); Serial.print(" bps... ");
    
    SENSOR_SERIAL.end();
    SENSOR_SERIAL.begin(b);
    sensor.setCurrentBaudRate(b);  // Tell the library the new wire speed (echo handling)
    delay(50);

    // Read Slave ID on broadcast address 0xFF
    int16_t id = sensor.readSlaveAddressBroadcast();
    if (id != -1 && id >= 1 && id <= 247) {
      Serial.println("\n\n[FOUND SENSOR!]");
      Serial.print("  Active Slave ID  : "); Serial.println(id);
      Serial.print("  Active Baud Rate : "); Serial.print(b); Serial.println(" bps");
      found = true;
      break;
    }
    Serial.println("No reply.");
  }

  if (!found) {
    Serial.println("\n[-] Scan Finished. Sensor not found at any speed.");
  }
}

void loop() {
  // Do nothing
}
