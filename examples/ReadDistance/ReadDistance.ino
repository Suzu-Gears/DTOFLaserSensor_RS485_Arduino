/**
 * @file ReadDistance.ino
 * @brief SDF-04D Laser Distance Sensor (RS485) Example Sketch
 * 
 * Target Hardware: Raspberry Pi Pico (RP2040/RP2350)
 * Interface: Waveshare Pico-2CH-RS485
 * 
 * This example automatically scans and connects to the sensor at common baud rates
 * (115200, 230400, or 9600 bps), then starts measuring distance.
 */

#include <SDF04D.h>

// --- Configuration ---
// Using Channel 0 (GP0/GP1) -> Serial1
// If using Channel 1 (GP4/GP5), change Serial1 to Serial2
#define RS485_SERIAL    Serial1
#define RS485_TX_PIN    0
#define RS485_RX_PIN    1

// Waveshare Pico-2CH-RS485 uses automatic flow control, so DE/RE pin is not used (-1).
// If using a generic RS485 module (e.g. MAX485) requiring manual DE/RE control,
// specify the GPIO pin number here.
#define RS485_DE_RE_PIN   -1 

// Sensor Modbus Slave Address (Default is 0x01)
#define SENSOR_ADDRESS    0x01

// Instantiate the sensor driver
SDF04D sensor(RS485_SERIAL, RS485_DE_RE_PIN, SENSOR_ADDRESS);

// Timing variables for non-blocking read demo
unsigned long lastRequestTime = 0;
const unsigned long requestInterval = 500; // Request every 500ms
bool isWaitingForResponse = false;

// Function declarations
bool autoDetectSensor();
void runNonBlockingDemo();
void runBlockingDemo();

void setup() {
  // Initialize USB Serial for PC debug output
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    // Wait up to 3 seconds for USB serial port to connect
  }
  Serial.println("--- Siman SDF-04D RS485 Arduino Example ---");

  // Configure UART pins for RP2040/RP2350 (Arduino-Pico Core)
  RS485_SERIAL.setTX(RS485_TX_PIN);
  RS485_SERIAL.setRX(RS485_RX_PIN);

  // Initialize the sensor library (sets up pin modes if DE/RE is configured)
  sensor.begin();

  // Automatically detect and connect to the sensor
  if (!autoDetectSensor()) {
    Serial.println("\n[ERROR] Sensor not detected at 115200, 230400, or 9600 bps.");
    Serial.println("Please check power connections, wiring, and GND common connection.");
    while (1) {
      delay(1000);
    }
  }

  Serial.println("Starting distance measurement loop...\n");
}

void loop() {
  // Demo 1: Non-blocking reading (Recommended for responsive applications)
  runNonBlockingDemo();
  
  // Demo 2: Blocking reading (Uncomment to test blocking style instead)
  // runBlockingDemo();
}

/**
 * @brief Auto-detects the sensor at 115200, 230400, and 9600 bps.
 */
bool autoDetectSensor() {
  uint32_t bauds[] = {115200, 230400, 9600};
  uint16_t version = 0;
  uint32_t serialNumber = 0;

  Serial.println("Detecting sensor...");
  for (int i = 0; i < 3; i++) {
    uint32_t b = bauds[i];
    Serial.print("  Trying ");
    Serial.print(b);
    Serial.println(" bps...");

    RS485_SERIAL.begin(b);
    delay(100);

    if (sensor.readModuleInfo(version, serialNumber)) {
      Serial.println("\n[SUCCESS] Sensor connected!");
      Serial.print("  Active Baudrate: ");
      Serial.print(b);
      Serial.println(" bps");
      Serial.print("  Software Version: V");
      Serial.print((version >> 8) & 0xFF);
      Serial.print(".");
      Serial.println(version & 0xFF, HEX);
      Serial.print("  Serial Number: ");
      Serial.println(serialNumber);
      Serial.println();
      return true;
    }
    delay(50);
  }
  return false;
}

/**
 * @brief Demonstration of non-blocking distance reading.
 */
void runNonBlockingDemo() {
  unsigned long currentMillis = millis();

  // 1. Periodically send a distance request
  if (!isWaitingForResponse && (currentMillis - lastRequestTime >= requestInterval)) {
    sensor.requestDistance();
    lastRequestTime = currentMillis;
    isWaitingForResponse = true;
  }

  // 2. If waiting, poll the sensor status
  if (isWaitingForResponse) {
    uint16_t distance = 0;
    SDF04D::State state = sensor.getDistanceProcess(distance);

    if (state == SDF04D::STATE_SUCCESS) {
      isWaitingForResponse = false;
      if (distance == 0xFFFF) {
        Serial.println("[Non-blocking] Distance: Out of range (0xFFFF)");
      } else {
        Serial.print("[Non-blocking] Distance: ");
        Serial.print(distance);
        Serial.println(" mm");
      }
    } else if (state == SDF04D::STATE_TIMEOUT) {
      isWaitingForResponse = false;
      Serial.println("[Non-blocking] Error: Response Timeout");
    } else if (state == SDF04D::STATE_ERROR_CRC) {
      isWaitingForResponse = false;
      Serial.println("[Non-blocking] Error: CRC verification failed");
    } else if (state == SDF04D::STATE_ERROR_RESPONSE) {
      isWaitingForResponse = false;
      Serial.println("[Non-blocking] Error: Invalid/Exception response received");
    }
  }
}

/**
 * @brief Demonstration of blocking distance reading.
 */
void runBlockingDemo() {
  // Read distance (blocking, default timeout: 200ms)
  int32_t result = sensor.readDistanceBlocking(200);

  if (result >= 0) {
    if (result == 0xFFFF) {
      Serial.println("[Blocking] Distance: Out of range (0xFFFF)");
    } else {
      Serial.print("[Blocking] Distance: ");
      Serial.print(result);
      Serial.println(" mm");
    }
  } else {
    Serial.println("[Blocking] Error: Communication failed or timeout");
  }

  // Wait 500ms before next measurement
  delay(500);
}
