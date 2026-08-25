/**
 * @file HardwareTest.ino
 * @brief 実機検証用スケッチ — ライブラリが仮定しているプロトコル仕様を実機で確認します。
 *
 * 検証項目:
 *   [1] FC04 (Read Input) での距離読み出し    — ライブラリの既定。動作するはず
 *   [2] FC03 (Read Holding) での距離読み出し  — マニュアル例はFC04だが、FC03も通るかの確認
 *   [3] エコーバックの有無                    — トランシーバが自送信を折り返すかの観察
 *   [4] 38400 bps の設定可否                  — レジスタ定義表に記載、実機未検証
 *   [5] 57600 bps の設定可否                  — レジスタ定義表に記載、実機未検証
 *   [6] 460800 bps が無視されることの再確認   — マニュアル例に記載だが実機で無効のはず
 *
 * ボーレート変更を伴うテスト([4]〜[6])は、完了後に元のボーレートへ復帰させます。
 * 万一途中で電源が切れた場合は AutoScan.ino で現在の設定を探してください。
 *
 * 対象: Raspberry Pi Pico (RP2040) + センサ1台の1:1接続
 * 結果はシリアルモニタ(115200bps)に表示されます。
 */

#include <DTOFLaserSensor_RS485.h>

#define SENSOR_SERIAL Serial1
constexpr int SENSOR_DE_RE_PIN = -1;  // -1 for transceivers with automatic direction control
constexpr int SENSOR_TX_PIN = 0;
constexpr int SENSOR_RX_PIN = 1;

DTOFLaserSensor sensor(SENSOR_SERIAL, DTOFLaserSensor::ADDR_BROADCAST, SENSOR_DE_RE_PIN);

uint32_t activeBaud = 0;  // スキャンで見つけた現在のボーレート
uint8_t activeId = 0;

// --- 低レベルヘルパー: 生フレーム送信(CRC自動付与) ---
void sendRawFrame(uint8_t *frame6) {
  uint16_t crc = DTOFLaserSensor::calculateCRC(frame6, 6);
  uint8_t frame[8];
  memcpy(frame, frame6, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  while (SENSOR_SERIAL.available() > 0) SENSOR_SERIAL.read();
  SENSOR_SERIAL.write(frame, 8);
  SENSOR_SERIAL.flush();
}

// --- 低レベルヘルパー: タイムアウトまで受信して全バイトをHEX表示、受信数を返す ---
uint8_t receiveRawDump(uint8_t *buf, uint8_t bufSize, uint32_t timeoutMs) {
  uint32_t start = millis();
  uint8_t n = 0;
  while (millis() - start < timeoutMs) {
    while (SENSOR_SERIAL.available() > 0 && n < bufSize) {
      buf[n++] = SENSOR_SERIAL.read();
    }
    delay(1);
  }
  Serial.print("    RX(");
  Serial.print(n);
  Serial.print("): ");
  for (uint8_t i = 0; i < n; i++) {
    if (buf[i] < 0x10) Serial.print("0");
    Serial.print(buf[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
  return n;
}

void switchBaud(uint32_t baud) {
  SENSOR_SERIAL.end();
  SENSOR_SERIAL.begin(baud);
  sensor.setCurrentBaudRate(baud);
  delay(50);
}

bool scanSensor() {
  const uint32_t bauds[] = { 9600, 19200, 38400, 57600, 115200, 230400, 256000 };
  for (int i = 0; i < 7; i++) {
    switchBaud(bauds[i]);
    int16_t id = sensor.readSlaveAddressBroadcast();
    if (id >= 1 && id <= 247) {
      activeBaud = bauds[i];
      activeId = id;
      return true;
    }
  }
  return false;
}

// ボーレート書き込みテスト: 設定 → 新速度で距離読み出し → 元に戻す
void testBaudRate(uint32_t targetBaud, const char *label) {
  Serial.print("\n--- ");
  Serial.print(label);
  Serial.print(": ");
  Serial.print(targetBaud);
  Serial.println(" bps ---");

  bool ack = sensor.setBaudRate(targetBaud);
  Serial.print("  Write ACK: ");
  Serial.println(ack ? "YES" : "NO (ignored or failed)");

  if (ack) {
    switchBaud(targetBaud);
    int32_t dist = sensor.readDistanceBlocking(300);
    Serial.print("  Distance read at new baud: ");
    if (dist >= 0) {
      Serial.print(dist);
      Serial.println(" mm -> [OK] baud rate WORKS");
    } else {
      Serial.println("FAILED -> ACKed but communication broken!");
    }
    // 元のボーレートへ復帰
    bool reverted = sensor.setBaudRate(activeBaud);
    switchBaud(activeBaud);
    Serial.print("  Reverted to ");
    Serial.print(activeBaud);
    Serial.print(" bps: ");
    Serial.println(reverted && sensor.readDistanceBlocking(300) >= 0 ? "[OK]" : "[FAILED - run AutoScan!]");
  } else {
    // ACKなし = 設定されていないはず。現速度のまま疎通確認
    int32_t dist = sensor.readDistanceBlocking(300);
    Serial.print("  Still communicating at ");
    Serial.print(activeBaud);
    Serial.print(" bps: ");
    Serial.println(dist >= 0 ? "[OK] value was ignored, settings unchanged" : "[NG] communication lost!");
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 5000);

  Serial.println("\n=== DTOFLaserSensor_RS485 Hardware Verification (SDF-04D / BT08M / BLR-4000) ===");

#if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350)
  SENSOR_SERIAL.setTX(SENSOR_TX_PIN);
  SENSOR_SERIAL.setRX(SENSOR_RX_PIN);
#endif
  SENSOR_SERIAL.begin(115200);
  sensor.begin(115200);

  Serial.println("Scanning for sensor...");
  if (!scanSensor()) {
    Serial.println("[ABORT] Sensor not found. Check wiring and power.");
    return;
  }
  Serial.print("Found: ID=");
  Serial.print(activeId);
  Serial.print(", baud=");
  Serial.print(activeBaud);
  Serial.println(" bps");

  // ---------------------------------------------------------------
  Serial.println("\n--- [1] Distance read via FC04 (library default) ---");
  int32_t d04 = sensor.readDistanceBlocking(300);
  Serial.print("  Result: ");
  if (d04 >= 0) {
    Serial.print(d04);
    Serial.println(" mm -> [OK]");
  } else {
    Serial.println("FAILED");
  }

  // ---------------------------------------------------------------
  Serial.println("\n--- [2] Distance read via FC03 (raw frame) ---");
  uint8_t req03[6] = { activeId, 0x03, 0x00, 0x00, 0x00, 0x01 };
  sendRawFrame(req03);
  uint8_t buf[32];
  uint8_t n = receiveRawDump(buf, sizeof(buf), 300);
  // 期待: [id 03 02 dH dL crc crc](正常) or [id 83 xx crc crc](例外) or エコーのみ/なし
  bool fc03ok = false;
  uint8_t len = n;
  uint8_t data[2];
  if (DTOFLaserSensor::tryParseFrame(buf, len, activeId, 0x03, 2, data) == DTOFLaserSensor::PARSE_OK) {
    fc03ok = true;
    Serial.print("  FC03 distance = ");
    Serial.print((data[0] << 8) | data[1]);
    Serial.println(" mm");
  }
  Serial.print("  Verdict: FC03 ");
  Serial.println(fc03ok ? "WORKS (sensor accepts both FCs)" : "does NOT work (FC04 only)");

  // ---------------------------------------------------------------
  Serial.println("\n--- [3] Echo-back observation ---");
  Serial.println("  Sending FC04 request WITHOUT clearing echo; dump everything received:");
  uint8_t req04[6] = { activeId, 0x04, 0x00, 0x00, 0x00, 0x01 };
  sendRawFrame(req04);
  n = receiveRawDump(buf, sizeof(buf), 300);
  if (n >= 15) {
    Serial.println("  Verdict: ECHO PRESENT (request + response both received)");
  } else if (n >= 7) {
    Serial.println("  Verdict: NO ECHO (response only)");
  } else {
    Serial.println("  Verdict: inconclusive (short read)");
  }

  // ---------------------------------------------------------------
  testBaudRate(38400, "[4] Baud test");
  testBaudRate(57600, "[5] Baud test");

  // ---------------------------------------------------------------
  Serial.println("\n--- [6] 460800 bps rejection (raw write, library refuses it) ---");
  uint8_t req460[6] = { activeId, 0x06, 0x00, 0x01, 0x12, 0x00 };  // 4608 = 0x1200
  sendRawFrame(req460);
  n = receiveRawDump(buf, sizeof(buf), 400);
  len = n;
  bool acked = (DTOFLaserSensor::tryParseFrame(buf, len, activeId, 0x06, 2, data) == DTOFLaserSensor::PARSE_OK);
  Serial.print("  Write ACK: ");
  Serial.println(acked ? "YES (unexpected!)" : "NO");
  int32_t regVal = sensor.readBaudRate();
  Serial.print("  Baud register now reads: ");
  Serial.print(regVal);
  Serial.print(" bps -> ");
  Serial.println(regVal == (int32_t)activeBaud ? "[OK] unchanged, 460800 ignored" : "[!] CHANGED - investigate");

  Serial.println("\n=== Verification complete. Copy this log into docs/PROTOCOL.md notes. ===");
}

void loop() {}
