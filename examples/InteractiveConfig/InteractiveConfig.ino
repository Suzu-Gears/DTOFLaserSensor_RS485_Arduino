/**
 * @file InteractiveConfig.ino
 * @brief Interactive configuration tool for DTOF Laser Distance Sensor.
 *
 * This sketch is designed generically for all Arduino-compatible MCUs using HardwareSerial
 * (Mega, ESP32, Teensy, Pico, etc.) and provides a state-driven CLI menu mirroring the
 * Processing tester model.
 *
 * Auto-Scan cycles through all supported baud rates on a 1:1 connection to automatically
 * find and synchronize the sensor's ID and baud rate parameters.
 *
 * NOTE: While the codebase is cross-platform, physical testing and validation during
 * development were only performed using a Raspberry Pi Pico (RP2040) and Waveshare Pico-2CH-RS485 shield.
 */

#include <DTOFLaserSensor_RS485.h>

// =========================================================================
// 1. PIN CONFIGURATION & SERIAL DECLARATION (Edit here easily)
// =========================================================================
#define SENSOR_SERIAL Serial1  // Hardware UART unit to RS485 Sensor (Pre-defined by MCU core)
#define INITIAL_BAUD 115200    // Default starting connection baud rate

constexpr int SENSOR_DE_RE_PIN = -1;  // -1 for transceivers with automatic direction control

// Pico-specific custom pins (Ignored on AVR Mega, ESP32, SAMD, Teensy etc.)
constexpr int SENSOR_TX_PIN = 0;
constexpr int SENSOR_RX_PIN = 1;

// =========================================================================
// CLI State machine states
// =========================================================================
enum MenuState {
  STATE_SHOW_MAIN_MENU,
  STATE_WAIT_MAIN_MENU,
  STATE_WAIT_TARGET_ID_INPUT,
  STATE_WAIT_WRITE_NEW_ADDR,
  STATE_WAIT_WRITE_NEW_BAUD,
  STATE_WAIT_RESET_CONFIRM
};

MenuState currentCLIState = STATE_SHOW_MAIN_MENU;

// Initialize using target ID 0x01 initially, and configured serial/direction pins
DTOFLaserSensor sensor(SENSOR_SERIAL, 0x01, SENSOR_DE_RE_PIN);

// --- Current Connection State ---
uint32_t currentBaud = INITIAL_BAUD;  // Active serial speed of MCU UART
uint8_t targetID = 0x01;              // Current Active target ID we send commands to

// Baud rates mapped to selections (460800 is ignored by real V3.1 hardware; see docs/PROTOCOL.md)
const uint32_t BAUD_OPTIONS[] = { 9600, 19200, 38400, 57600, 115200, 230400, 256000 };
constexpr int NUM_BAUD_OPTIONS = 7;

void setup() {
  Serial.begin(115200);  // PC USB Serial

  // Wait up to 3 seconds for Serial Monitor
  uint32_t startWait = millis();
  while (!Serial && (millis() - startWait < 3000)) {
    delay(10);
  }

  Serial.println("\n========================================================");
  Serial.println("Siman SDF-04D RS485 Laser Distance Sensor Interactive Configuration Tool");
  Serial.println("========================================================");
  Serial.print("Wiring: DE/RE Pin = ");
  Serial.println(SENSOR_DE_RE_PIN == -1 ? "None (Auto-Flow Control)" : String(SENSOR_DE_RE_PIN));

  // Safe pin-mapping redirection (compiled only on RP2040/RP2350 cores)
#if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350) || defined(ARDUINO_RASPBERRY_PI_PICO)
  SENSOR_SERIAL.setTX(SENSOR_TX_PIN);
  SENSOR_SERIAL.setRX(SENSOR_RX_PIN);
#endif

  SENSOR_SERIAL.begin(currentBaud);
  sensor.begin(currentBaud);

  Serial.println("System Ready.");
}

void loop() {
  switch (currentCLIState) {

    case STATE_SHOW_MAIN_MENU:
      showMainMenu();
      currentCLIState = STATE_WAIT_MAIN_MENU;
      break;

    case STATE_WAIT_MAIN_MENU:
      if (Serial.available() > 0) {
        char cmd = Serial.read();
        clearSerialBuffer();
        handleMainMenuChoice(cmd);
      }
      break;

    case STATE_WAIT_TARGET_ID_INPUT:
      if (Serial.available() > 0) {
        int inputVal = Serial.parseInt();
        clearSerialBuffer();
        if (inputVal == 0) {
          Serial.println("Canceled.");
        } else if (inputVal < 1 || inputVal > 247) {
          Serial.println("Invalid ID! Must be between 1 and 247. Canceled.");
        } else {
          targetID = (uint8_t)inputVal;
          sensor.setTargetAddress(targetID);  // Local cache only -- no bus traffic
          Serial.print("[+] Active Target ID set to: ");
          Serial.println(targetID);
        }
        currentCLIState = STATE_SHOW_MAIN_MENU;
      }
      break;

    case STATE_WAIT_WRITE_NEW_ADDR:
      if (Serial.available() > 0) {
        int inputVal = Serial.parseInt();
        clearSerialBuffer();
        if (inputVal == 0) {
          Serial.println("Canceled.");
        } else if (inputVal < 1 || inputVal > 247) {
          Serial.println("Invalid Slave ID! Range must be 1 to 247. Canceled.");
        } else {
          executeAddressChange(inputVal);
        }
        currentCLIState = STATE_SHOW_MAIN_MENU;
      }
      break;

    case STATE_WAIT_WRITE_NEW_BAUD:
      if (Serial.available() > 0) {
        char sel = Serial.read();
        clearSerialBuffer();
        int idx = sel - '0';
        if (sel == '0' || idx == 0) {
          Serial.println("Canceled.");
        } else if (idx < 1 || idx > NUM_BAUD_OPTIONS) {
          Serial.println("Invalid speed selection. Canceled.");
        } else {
          executeBaudRateChange(BAUD_OPTIONS[idx - 1]);
        }
        currentCLIState = STATE_SHOW_MAIN_MENU;
      }
      break;

    case STATE_WAIT_RESET_CONFIRM:
      if (Serial.available() > 0) {
        char confirm = Serial.read();
        clearSerialBuffer();
        if (confirm == 'y' || confirm == 'Y') {
          executeFactoryReset();
        } else {
          Serial.println("Factory Reset Canceled.");
        }
        currentCLIState = STATE_SHOW_MAIN_MENU;
      }
      break;
  }
}

// ==========================================
// Helper UI Functions
// ==========================================

void printTxRx() {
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

void clearSerialBuffer() {
  delay(10);  // Small wait for any trailing characters
  while (Serial.available() > 0) {
    Serial.read();
  }
}

void showMainMenu() {
  Serial.println("\n========================================================");
  Serial.print("  [MCU Connection Baud] : ");
  Serial.print(currentBaud);
  Serial.println(" bps");
  Serial.print("  [Active Target ID]    : ");
  Serial.println(targetID);
  Serial.println("========================================================");
  Serial.println(" S: [AUTO-SCAN] Search sensor speed/ID on 1:1 connection");
  Serial.println(" 1: Read Distance (FC 0x04)");
  Serial.println(" 2: Read Software Version (FC 0x03, Reg 4)");
  Serial.println(" 3: Read Serial Number (FC 0x03, Reg 5)");
  Serial.println(" 4: Read EEPROM Baud Rate Config (FC 0x03, Reg 1)");
  Serial.println(" 5: Change Active Target ID (MCU local cache)");
  Serial.println(" A: WRITE Slave Address Change (Target ID -> New ID)");
  Serial.println(" B: WRITE Baud Rate Change (Target ID -> New Baud)");
  Serial.println(" F: WRITE Factory Reset (Target ID -> Defaults)");
  Serial.println("--------------------------------------------------------");
  Serial.print("Enter choice (S, 1-5, A, B, F): ");
}

void handleMainMenuChoice(char choice) {
  switch (choice) {
    case 's':
    case 'S':
      executeAutoScan();
      currentCLIState = STATE_SHOW_MAIN_MENU;
      break;
    case '1':
      readDistanceOnce();
      currentCLIState = STATE_SHOW_MAIN_MENU;
      break;
    case '2':
      readSoftwareVersion();
      currentCLIState = STATE_SHOW_MAIN_MENU;
      break;
    case '3':
      readSerialNumber();
      currentCLIState = STATE_SHOW_MAIN_MENU;
      break;
    case '4':
      readEEPROMBaudRate();
      currentCLIState = STATE_SHOW_MAIN_MENU;
      break;
    case '5':
      Serial.print("\nEnter new target Slave Address (1-247, or 0 to Cancel): ");
      currentCLIState = STATE_WAIT_TARGET_ID_INPUT;
      break;
    case 'a':
    case 'A':
      Serial.print("\nEnter new Slave Address ID to WRITE to sensor (1-247, or 0 to Cancel): ");
      currentCLIState = STATE_WAIT_WRITE_NEW_ADDR;
      break;
    case 'b':
    case 'B':
      Serial.println("\nSelect Baud Rate to WRITE to sensor:");
      Serial.println(" 0: Cancel");
      Serial.println(" 1: 9600 bps");
      Serial.println(" 2: 19200 bps");
      Serial.println(" 3: 38400 bps");
      Serial.println(" 4: 57600 bps");
      Serial.println(" 5: 115200 bps");
      Serial.println(" 6: 230400 bps");
      Serial.println(" 7: 256000 bps");
      Serial.print("Select speed (0-7): ");
      currentCLIState = STATE_WAIT_WRITE_NEW_BAUD;
      break;
    case 'f':
    case 'F':
      Serial.print("\nAre you sure you want to reset sensor ");
      Serial.print(targetID);
      Serial.print(" to factory defaults? (Y/N): ");
      currentCLIState = STATE_WAIT_RESET_CONFIRM;
      break;
    default:
      Serial.println("\nInvalid selection!");
      currentCLIState = STATE_SHOW_MAIN_MENU;
      break;
  }
}

// ==========================================
// Modbus Transaction Executors
// ==========================================

void executeAutoScan() {
  Serial.println("\n=============================================");
  Serial.println("[AUTO-SCAN] Searching sensor on 1:1 connection...");
  Serial.println("=============================================");

  bool found = false;

  for (int i = 0; i < NUM_BAUD_OPTIONS; i++) {
    uint32_t baud = BAUD_OPTIONS[i];
    Serial.print("Scanning at ");
    Serial.print(baud);
    Serial.print(" bps... ");

    SENSOR_SERIAL.end();
    SENSOR_SERIAL.begin(baud);
    sensor.setCurrentBaudRate(baud);
    delay(50);

    // Broadcast Scan (uses 0xFF)
    int16_t addr = sensor.readSlaveAddressBroadcast();
    printTxRx();

    if (addr != -1 && addr >= 1 && addr <= 247) {
      Serial.println("\n[+] FOUND!");
      Serial.print("    -> Slave Address (ID) : ");
      Serial.println(addr);
      Serial.print("    -> Active Baud Rate   : ");
      Serial.print(baud);
      Serial.println(" bps");

      currentBaud = baud;
      targetID = addr;  // readSlaveAddressBroadcast() already updated the library cache
      found = true;
      break;
    } else {
      Serial.println("No reply.");
    }
  }

  if (!found) {
    Serial.println("\n[-] Auto-Scan Failed. Sensor did not reply at any speed.");
    Serial.print("    Reverting MCU port speed to previous baud: ");
    Serial.print(currentBaud);
    Serial.println(" bps.");
    SENSOR_SERIAL.end();
    SENSOR_SERIAL.begin(currentBaud);
    sensor.setCurrentBaudRate(currentBaud);
  }
  Serial.println("=============================================");
}

void readDistanceOnce() {
  Serial.print("\nReading distance from Target ID ");
  Serial.print(targetID);
  Serial.println("...");

  int32_t dist = sensor.readDistanceBlocking(200);
  printTxRx();
  if (dist == -1) {
    Serial.println("[-] Result: TIMEOUT / No response.");
  } else if (dist == 65535) {
    Serial.println("[!] Result: Out of Range / Measurement Error (65535 mm)");
  } else {
    Serial.print("[+] Result: Distance = ");
    Serial.print(dist);
    Serial.println(" mm");
  }
}

void readSoftwareVersion() {
  Serial.print("\nQuerying Version for Target ID ");
  Serial.print(targetID);
  Serial.println("...");

  int32_t version = sensor.readSoftwareVersion();
  printTxRx();
  if (version != -1) {
    Serial.print("[+] Firmware Version: V");
    Serial.print((version >> 8) & 0xFF);
    Serial.print(".");
    Serial.println(version & 0xFF);
  } else {
    Serial.println("[-] Error: Failed to read Software Version (Timeout).");
  }
}

void printUint64(uint64_t value) {
  char buffer[21];
  int idx = 20;
  buffer[idx] = '\0';
  if (value == 0) {
    buffer[--idx] = '0';
  } else {
    while (value > 0) {
      buffer[--idx] = '0' + (value % 10);
      value /= 10;
    }
  }
  Serial.print(&buffer[idx]);
}

void readSerialNumber() {
  Serial.print("\nQuerying Serial Number for Target ID ");
  Serial.print(targetID);
  Serial.println("...");

  int64_t serialNum = sensor.readSerialNumber();
  printTxRx();
  if (serialNum != -1) {
    Serial.print("[+] Serial Number: ");
    printUint64((uint64_t)serialNum);
    Serial.print(" (0x");
    uint32_t high = (uint32_t)(serialNum >> 32);
    uint32_t low = (uint32_t)(serialNum & 0xFFFFFFFF);
    if (high > 0) {
      Serial.print(high, HEX);
      if (low < 0x10000000) Serial.print("0");
      if (low < 0x01000000) Serial.print("0");
      if (low < 0x00100000) Serial.print("0");
      if (low < 0x00010000) Serial.print("0");
      if (low < 0x00001000) Serial.print("0");
      if (low < 0x00000100) Serial.print("0");
      if (low < 0x00000010) Serial.print("0");
    }
    Serial.print(low, HEX);
    Serial.println(")");
  } else {
    Serial.println("[-] Error: Failed to read Serial Number (Timeout).");
  }
}

void readEEPROMBaudRate() {
  Serial.print("\nQuerying EEPROM Baud rate configuration for Target ID ");
  Serial.print(targetID);
  Serial.println("...");

  int32_t val = sensor.readBaudRate();
  printTxRx();
  if (val != -1) {
    Serial.print("[+] EEPROM Baud Rate: ");
    Serial.print(val);
    Serial.println(" bps");
  } else {
    Serial.println("[-] Error: Failed to read EEPROM Baud configuration (Timeout).");
  }
}

void executeAddressChange(uint8_t newAddr) {
  Serial.print("\n[Writing Slave Address ID: ");
  Serial.print(targetID);
  Serial.print(" -> ");
  Serial.print(newAddr);
  Serial.println("]");

  bool success = sensor.setSlaveAddress(newAddr);
  printTxRx();
  if (success) {
    Serial.println("[+] Success: Sensor returned ACK. Address updated successfully.");
    targetID = newAddr;  // Sync Target ID
  } else {
    Serial.println("[-] Error: Sensor did not reply. Address change failed.");
  }
}

void executeBaudRateChange(uint32_t targetBaud) {
  Serial.print("\n[Writing Baud Rate Change: ");
  Serial.print(targetID);
  Serial.print(" -> ");
  Serial.print(targetBaud);
  Serial.println(" bps]");

  bool success = sensor.setBaudRate(targetBaud);
  printTxRx();
  if (success) {
    Serial.println("[+] Success: Sensor returned ACK. Baud configured.");

    // Automatically reinitialize local port to maintain connection sync
    Serial.print("Changing local MCU serial speed to ");
    Serial.print(targetBaud);
    Serial.println(" bps...");

    SENSOR_SERIAL.end();
    SENSOR_SERIAL.begin(targetBaud);
    sensor.setCurrentBaudRate(targetBaud);
    currentBaud = targetBaud;

    delay(200);  // Wait for hardware transceiver to stabilize
    Serial.println("[+] Port speed synchronized.");
  } else {
    Serial.println("[-] Error: Sensor did not reply. Baud rate change failed.");
  }
}

void executeFactoryReset() {
  Serial.print("\n[Sending Factory Reset: Target ID ");
  Serial.print(targetID);
  Serial.println("]");

  bool success = sensor.factoryReset();
  printTxRx();
  if (success) {
    Serial.println("[+] Success: Sensor returned ACK and reset to factory defaults.");

    // Auto-align local MCU parameters: Defaults to ID 1, 115200 bps
    Serial.println("Aligning local MCU port speed to default 115200 bps & ID 1...");
    SENSOR_SERIAL.end();
    SENSOR_SERIAL.begin(115200);
    sensor.setCurrentBaudRate(115200);
    currentBaud = 115200;
    targetID = 1;  // factoryReset() already updated the library cache to ID 1

    delay(200);
    Serial.println("[+] System default alignment completed.");
  } else {
    Serial.println("[-] Error: Sensor did not reply. Factory reset failed.");
  }
}
