# SDF-04D リファクタリング提案 — DAMIAO IMU CAN ライブラリとの比較分析

## 1. 両ライブラリの構造比較

### アーキテクチャ概観

```
DAMIAO IMU CAN (446行)                    SDF-04D Modbus (571行)
━━━━━━━━━━━━━━━━━━━━━━                    ━━━━━━━━━━━━━━━━━━━━━━━

┌─────────────────────┐                    ┌─────────────────────┐
│ Public API Layer    │                    │ Public API Layer    │
│ requestXXXX()       │                    │ requestDistance()   │
│ readXXXX()          │                    │ readDistanceBlocking│
│ writeReg()          │                    │ setSlaveAddress()   │
│ readReg()           │                    │ setBaudRate()       │
│ getXXXX()           │                    │ readBaudRate()      │
└────────┬────────────┘                    └────────┬────────────┘
         │                                          │
┌────────▼────────────┐                    ┌────────▼────────────┐
│ Core I/O Layer      │                    │ Core I/O Layer      │
│ sendCmd()       [1] │                    │ sendModbusReadReq() │
│ receiveRegResp()    │                    │ sendModbusWriteReq()│
│ receiveFeedback()   │                    │ receiveModbusResp() │
│ canWrite()          │                    │ receiveModbusRaw()  │
└────────┬────────────┘                    │ sendModbusFrame()   │
         │                                 │ alignRxBuffer()     │
┌────────▼────────────┐                    │ shiftRxBuffer()     │
│ Data Parser Layer   │                    │ calculateCRC()      │
│ updateAccel()       │                    └─────────────────────┘
│ updateGyro()        │
│ updateEuler()       │
│ updateQuaternion()  │
│ uint_to_float()     │
└─────────────────────┘
```

### 数値で見る比較

| 指標 | DAMIAO IMU CAN | SDF-04D Modbus | 差異 |
|:---|:---:|:---:|:---|
| **総行数** | 446 | 571 | SDF-04D が +28% |
| **レジスタ数** | 16 | 6 | IMU が 2.7倍 |
| **Public メソッド数** | 30+ | 15 | IMU が 2倍 |
| **Core I/O 関数数** | 4 | 7 | SDF-04D が 1.75倍 |
| **送信の最小共通関数** | `sendCmd()` 1つ | `sendModbusFrame()` 1つ | 同等 |
| **受信の最小共通関数** | `receiveRegResponse()` 1つ | `receiveModbusResponseRaw()` 1つ | 同等 |
| **ラッパー関数(送信)** | なし (sendCmd直接) | `sendModbusReadRequest()` + `sendModbusWriteRequest()` | SDF-04D が +2 |
| **ラッパー関数(受信)** | なし | `receiveModbusResponse()` | SDF-04D が +1 |
| **バッファシフト処理** | 0 | 3箇所 | SDF-04D のみ |
| **マジックナンバー** | 定数化済み | 散在 | SDF-04D に課題 |
| **デバッグバッファ** | なし | 128バイト常駐 | SDF-04D のみ |

---

## 2. DAMIAO IMU CAN ライブラリの設計パターン分析

### パターン 1: 最小コアの `sendCmd` / `receiveRegResponse` ペア

IMU ライブラリの最大の特徴は、**すべてのレジスタ操作が `sendCmd()` → `receiveRegResponse()` の1ペアに集約**されていること。

```cpp
// IMU: 送信は1関数で完結
bool sendCmd(RegId reg_id, CmdMode rw, uint32_t data);

// IMU: 受信も1関数で完結（タイムアウト付き）
AskId receiveRegResponse(RegId expected_reg_id, uint32_t& rxData, 
                          std::optional<uint32_t> timeout_ms_opt);

// IMU: 読み書きは上記2つの組み合わせだけで実現
std::optional<uint32_t> readReg(RegId reg_id, ...) {
    if (!sendCmd(reg_id, CmdMode::READ, 0)) return std::nullopt;
    uint32_t rxData = 0;
    if (receiveRegResponse(reg_id, rxData, ...) != AskId::SUCCESS) return std::nullopt;
    return rxData;
}

bool writeReg(RegId reg_id, uint32_t data, ...) {
    if (!sendCmd(reg_id, CmdMode::WRITE, data)) return false;
    uint32_t rxData;
    return receiveRegResponse(reg_id, rxData, ...) == AskId::SUCCESS;
}
```

**対して SDF-04D は中間ラッパーが多い:**

```
sendModbusFrame()           ← 実体（IMUの sendCmd に相当）
  ↑ sendModbusReadRequest()  ← 薄いラッパー（不要では?）
  ↑ sendModbusWriteRequest() ← 薄いラッパー（不要では?）

receiveModbusResponseRaw()  ← 実体（IMUの receiveRegResponse に相当）
  ↑ receiveModbusResponse()  ← 薄いラッパー（不要では?）
```

### パターン 2: `readReg` / `writeReg` 汎用ペアによる Public API の簡潔さ

IMU では、全パラメータの読み書きが `readReg()` / `writeReg()` の呼び出しに帰着する。Public メソッドは「何のレジスタか」だけを指定する1行の薄いラッパー:

```cpp
// IMU: 各 Public メソッドがワンライナー
std::optional<CAN_Baudrate> getBaudrate() {
    auto response = readReg(RegId::SET_BAUD);
    if (response.has_value()) return static_cast<CAN_Baudrate>(response.value());
    return std::nullopt;
}
bool setBaudrate(CAN_Baudrate baud) {
    return writeReg(RegId::SET_BAUD, static_cast<uint8_t>(baud));
}
```

**対して SDF-04D は、メソッドごとに送信→受信→パースを個別に記述:**

```cpp
// SDF-04D: 各メソッドが送信・受信・変換を毎回記述
int32_t readBaudRate() {
    sendModbusReadRequest(_slaveAddress, REG_BAUD_RATE, 1);  // 送信
    uint8_t data[2];
    if (receiveModbusResponse(..., data, 2, 300)) {          // 受信
        uint16_t val = (data[0] << 8) | data[1];            // パース
        return static_cast<int32_t>(val) * 100;              // 変換
    }
    return -1;
}
```

### パターン 3: 非同期/同期の明確な分離

IMU ライブラリでは非同期と同期の責務が明確に分離されている:

| 操作 | 非同期（ノンブロッキング） | 同期（ブロッキング） |
|:---|:---|:---|
| IMU | `requestXXXX()` + `update()` | `readXXXX()` |
| SDF-04D | `requestDistance()` + `getDistanceProcess()` | `readDistanceBlocking()` |

IMU の `readXXXX()` は内部で `requestXXXX()` を呼び、`receiveFeedback()` で応答を待つだけ。SDF-04D の `readDistanceBlocking()` は `_timeoutMs` の退避・復元という fragile な処理が入っている。

### パターン 4: `std::optional` によるエラー表現

IMU ライブラリでは読み出し結果を `std::optional<T>` で返す。「値があるかないか」が型レベルで表現され、`-1` マジックナンバーによるエラー表現が不要:

```cpp
// IMU: 型安全なエラー表現
std::optional<uint32_t> readReg(RegId reg_id, ...);

// SDF-04D: -1 によるエラー表現（失敗原因不明）
int32_t readBaudRate();  // -1 = エラー
int64_t readSerialNumber();  // -1 = エラー
```

---

## 3. リファクタリング提案: IMU パターンの SDF-04D への適用

### R-C1. 中間ラッパーの削除 — Core I/O を2関数に集約

**目的:** IMU の `sendCmd` / `receiveRegResponse` パターンに倣い、Core I/O 層を最小化

**現状 (7関数):**
```
sendModbusFrame()
├── sendModbusReadRequest()   ← 削除候補
├── sendModbusWriteRequest()  ← 削除候補
receiveModbusResponseRaw()
├── receiveModbusResponse()   ← 削除候補
alignRxBuffer()
├── shiftRxBuffer()           ← 統合候補
calculateCRC()
```

**提案 (4関数):**
```
sendModbusFrame()             ← そのまま
receiveModbusResponseRaw()    ← そのまま
alignBuffer()                 ← shiftRxBuffer を統合
calculateCRC()                ← static化
```

**具体的な変更:**

```cpp
// 削除: sendModbusReadRequest / sendModbusWriteRequest
// Public メソッドから直接 sendModbusFrame を呼ぶ

// Before:
int32_t readBaudRate() {
    sendModbusReadRequest(_slaveAddress, REG_BAUD_RATE, 1);  // ← 削除対象
    ...
}

// After:
int32_t readBaudRate() {
    sendModbusFrame(_slaveAddress, 
                    static_cast<uint8_t>(REG_BAUD_RATE.readFC),
                    REG_BAUD_RATE.address, 1);
    ...
}
```

ただし、`RegDef` の readFC/writeFC ガード（`Function::NONE` チェック）は有用なので、中間ラッパーを削除する代わりに `sendModbusFrame` 内にガードを移動するか、**`readReg` / `writeReg` 汎用関数**で吸収する（R-C2 参照）。

---

### R-C2. `readReg` / `writeReg` 汎用ペアの導入 — 最大の改善ポイント

**目的:** IMU の `readReg` / `writeReg` パターンに倣い、全レジスタ操作を2つの汎用関数に集約

これが**最も投資対効果の高い変更**であり、コード量の大幅な削減が見込める。

```cpp
private:
  // --- 汎用レジスタ読み書き (IMU の readReg/writeReg に相当) ---

  /// @brief 汎用レジスタ読み出し。送信→受信→パースを一括で行う。
  /// @param reg レジスタ定義
  /// @param registerCount 要求するレジスタ数
  /// @param dataDest 受信データ格納先
  /// @param dataBytes 期待するデータバイト数
  /// @param timeoutMs タイムアウト (ms)
  /// @return 成功なら true
  bool readReg(const RegDef& reg, uint16_t registerCount,
               uint8_t* dataDest, uint8_t dataBytes,
               uint32_t timeoutMs = 300) {
    if (reg.readFC == Function::NONE) return false;
    sendModbusFrame(_slaveAddress, static_cast<uint8_t>(reg.readFC),
                    reg.address, registerCount);
    return receiveModbusResponseRaw(_slaveAddress,
                                    static_cast<uint8_t>(reg.readFC),
                                    dataDest, dataBytes, timeoutMs);
  }

  /// @brief 汎用レジスタ書き込み。送信→応答検証を一括で行う。
  bool writeReg(const RegDef& reg, uint16_t value,
                uint32_t timeoutMs = 300) {
    if (reg.writeFC == Function::NONE) return false;
    sendModbusFrame(_slaveAddress, static_cast<uint8_t>(reg.writeFC),
                    reg.address, value);
    uint8_t rxData[2];
    return receiveModbusResponseRaw(_slaveAddress,
                                    static_cast<uint8_t>(reg.writeFC),
                                    rxData, 2, timeoutMs);
  }
```

**適用後の Public API の変化:**

```cpp
// ━━━ Before (各メソッドが送信・受信・パースを個別記述) ━━━

int32_t readBaudRate() {
    sendModbusReadRequest(_slaveAddress, REG_BAUD_RATE, 1);
    uint8_t data[2];
    if (receiveModbusResponse(_slaveAddress, REG_BAUD_RATE, data, 2, 300)) {
        uint16_t val = (data[0] << 8) | data[1];
        return static_cast<int32_t>(val) * 100;
    }
    return -1;
}

int32_t readSoftwareVersion() {
    sendModbusReadRequest(_slaveAddress, REG_SOFTWARE_VERSION, 1);
    uint8_t data[2];
    if (receiveModbusResponse(_slaveAddress, REG_SOFTWARE_VERSION, data, 2, 300)) {
        return (data[0] << 8) | data[1];
    }
    return -1;
}

bool setSlaveAddress(uint8_t newAddress) {
    if (newAddress < 1 || newAddress > 247) return false;
    sendModbusWriteRequest(_slaveAddress, REG_SLAVE_ADDRESS, newAddress);
    uint8_t rxData[2];
    if (receiveModbusResponseRaw(_slaveAddress, 
        static_cast<uint8_t>(REG_SLAVE_ADDRESS.writeFC), rxData, 2, 300)) {
        _slaveAddress = newAddress;
        return true;
    }
    return false;
}

// ━━━ After (readReg/writeReg で簡潔に) ━━━

int32_t readBaudRate() {
    uint8_t data[2];
    if (!readReg(REG_BAUD_RATE, 1, data, 2)) return -1;
    _currentBaudRate = static_cast<uint32_t>((data[0] << 8) | data[1]) * 100;
    return static_cast<int32_t>(_currentBaudRate);
}

int32_t readSoftwareVersion() {
    uint8_t data[2];
    if (!readReg(REG_SOFTWARE_VERSION, 1, data, 2)) return -1;
    return (data[0] << 8) | data[1];
}

bool setSlaveAddress(uint8_t newAddress) {
    if (newAddress < 1 || newAddress > 247) return false;
    if (!writeReg(REG_SLAVE_ADDRESS, newAddress)) return false;
    _slaveAddress = newAddress;
    return true;
}
```

**削減効果の試算:**

| メソッド | Before (行) | After (行) | 削減 |
|:---|:---:|:---:|:---:|
| `readBaudRate()` | 7 | 4 | -43% |
| `readSoftwareVersion()` | 6 | 4 | -33% |
| `readSerialNumber()` | 6 | 4 | -33% |
| `readModuleInfo()` | 10 | 7 | -30% |
| `setSlaveAddress()` | 11 | 4 | -64% |
| `setBaudRate(BaudRate)` | 8 | 5 | -38% |
| `factoryReset()` | 9 | 6 | -33% |
| **削除される中間関数** | — | — | **-20行** |
| **合計削減** | | | **~60行** |

---

### R-C3. ブロードキャスト読み出しの `readReg` 統合

`readSlaveAddressBroadcast()` は「宛先が `0xFF`」という点だけが他と異なる。`readReg` にオプション引数を追加するか、別途薄いヘルパーで対応:

```cpp
// overriddenAddr を追加して、ブロードキャスト読み出しにも対応
bool readReg(const RegDef& reg, uint16_t registerCount,
             uint8_t* dataDest, uint8_t dataBytes,
             uint32_t timeoutMs = 300,
             uint8_t overrideAddr = 0) {
    uint8_t addr = (overrideAddr != 0) ? overrideAddr : _slaveAddress;
    if (reg.readFC == Function::NONE) return false;
    sendModbusFrame(addr, static_cast<uint8_t>(reg.readFC),
                    reg.address, registerCount);
    return receiveModbusResponseRaw(addr, static_cast<uint8_t>(reg.readFC),
                                    dataDest, dataBytes, timeoutMs);
}

// Public:
int16_t readSlaveAddressBroadcast() {
    uint8_t data[2];
    if (!readReg(REG_SLAVE_ADDRESS, 1, data, 2, 300, BROADCAST_ADDRESS)) return -1;
    _slaveAddress = static_cast<uint8_t>((data[0] << 8) | data[1]);
    return _slaveAddress;
}
```

---

### R-C4. 非同期 API のタイムアウト分離

IMU の非同期パターン（`requestXXXX()` → `update()`）に倣い、`readDistanceBlocking` を内部状態 `_timeoutMs` の退避なしで実現する:

```cpp
int32_t readDistanceBlocking(uint32_t timeoutMs = 200) {
    requestDistance();  // 非同期リクエスト送信

    uint16_t distance = 0xFFFF;
    uint32_t startTime = millis();

    while (millis() - startTime < timeoutMs) {
        State st = getDistanceProcess(distance);
        if (st == STATE_SUCCESS) return distance;
        if (st != STATE_WAITING) return -1;
        delay(1);
    }

    _state = STATE_IDLE;
    return -1;
}
```

`_timeoutMs` は非同期 API 専用とし、`readDistanceBlocking` はローカルの `timeoutMs` だけで完結。`_timeoutMs` の退避・復元コードを完全に削除する。

---

### R-C5. リファクタリング後の全体像

```cpp
class SDF04D {
public:
  // --- 型定義 (変更なし) ---
  enum State { ... };
  enum class BaudRate : uint16_t { ... };
  enum class Function : uint8_t { ... };
  struct RegDef { ... };

  // --- 定数 ---
  static constexpr uint32_t DEFAULT_BAUD_RATE = 115200;
  static constexpr uint8_t  DEFAULT_SLAVE_ADDRESS = 0x01;
  static constexpr uint8_t  BROADCAST_ADDRESS = 0xFF;
  static constexpr RegDef REG_DISTANCE = { ... };
  // ... 他のレジスタ定義 ...

  // --- コンストラクタ / 初期化 ---
  SDF04D(Stream& serial, uint8_t slaveAddress = 0x01, int deRePin = -1);
  void begin();

  // --- 非同期距離読み出し API ---
  void requestDistance();
  State getDistanceProcess(uint16_t& distance);

  // --- 同期 API ---
  int32_t readDistanceBlocking(uint32_t timeoutMs = 200);
  int32_t readBaudRate();          // ← readReg で簡潔に
  int32_t readSoftwareVersion();   // ← readReg で簡潔に
  int64_t readSerialNumber();      // ← readReg で簡潔に
  bool readModuleInfo(...);        // ← readReg で簡潔に
  int16_t readSlaveAddressBroadcast();  // ← readReg(overrideAddr) で簡潔に

  // --- 書き込み API ---
  bool setSlaveAddress(uint8_t);   // ← writeReg で簡潔に
  bool setBaudRate(BaudRate);      // ← writeReg で簡潔に
  bool setBaudRate(uint32_t);
  bool factoryReset();             // ← writeReg で簡潔に

  // --- ゲッター ---
  uint8_t getSlaveAddress() const;
  uint32_t getCurrentBaudRate() const;

private:
  // === Core I/O (最小限: IMU パターン) ===
  bool readReg(const RegDef& reg, uint16_t count,
               uint8_t* dest, uint8_t bytes,
               uint32_t timeoutMs = 300, uint8_t overrideAddr = 0);
  bool writeReg(const RegDef& reg, uint16_t value,
                uint32_t timeoutMs = 300);

  // === 低レベル Modbus I/O (2関数のみ) ===
  void sendModbusFrame(...);
  bool receiveModbusResponseRaw(...);

  // === ユーティリティ ===
  static uint16_t calculateCRC(const uint8_t* data, uint16_t length);
  static void shiftBuffer(uint8_t* buf, uint8_t& length);

  // === メンバ変数 ===
  Stream& _serial;
  int _deRePin;
  uint8_t _slaveAddress;
  State _state;
  uint32_t _queryTime;
  uint32_t _timeoutMs;
  uint32_t _currentBaudRate;

  static constexpr uint8_t BUFFER_SIZE = 32;
  uint8_t _rxBuffer[BUFFER_SIZE];
  uint8_t _rxIndex;

#ifdef SDF04D_DEBUG
  uint8_t _lastTxBuffer[BUFFER_SIZE];
  uint8_t _lastTxLength;
  uint8_t _lastRxBuffer[BUFFER_SIZE];
  uint8_t _lastRxLength;
#endif
};
```

---

## 4. 変更の優先度と互換性

| 優先度 | 提案 | 工数 | 互換性 | IMU からの着想 |
|:---:|:---|:---:|:---:|:---|
| 🔴 **即時** | R-C2: `readReg`/`writeReg` 導入 | 中 | ✅ 完全互換 | `readReg`/`writeReg` パターン |
| 🔴 **即時** | R-C1: 中間ラッパー削除 | 小 | ✅ 完全互換 | `sendCmd` 直接呼び出し |
| 🟡 **次期** | R-C4: タイムアウト分離 | 小 | ✅ 完全互換 | 非同期/同期の明確な分離 |
| 🟡 **次期** | R-C3: ブロードキャスト統合 | 小 | ✅ 完全互換 | コード統一 |
| 🟢 **将来** | `std::optional` エラー表現 | 中 | ⚠️ API変更 | `optional` パターン |

> ⚠️ `std::optional` はArduino AVR (ATmega328P) では C++17 非対応のため使用不可。RP2040/ESP32 等の C++17 対応環境のみ。REFACTORING.md で提案した `Result` 構造体はAVR互換の代替手段。

---

## 5. 変更前後のコード量比較 (予測)

| 領域 | Before | After | 差分 |
|:---|:---:|:---:|:---:|
| Public API メソッド群 | ~170行 | ~110行 | **-35%** |
| Core I/O 関数 | ~140行 (7関数) | ~100行 (4関数) | **-29%** |
| ユーティリティ | ~30行 | ~15行 | **-50%** |
| **合計** | **~571行** | **~440行** | **~-23%** |

---

## 6. まとめ

DAMIAO IMU CAN ライブラリから学ぶべき最大のパターンは:

> **「汎用の readReg / writeReg ペアを Core に据え、Public API は RegDef を渡すだけのワンライナーにする」**

SDF-04D はすでに `RegDef` パターンを持っており、これは IMU の `RegId` に相当する。基盤は整っているが、**`readReg` / `writeReg` の汎用関数が欠けている**ため、各 Public メソッドが送信・受信・パースを毎回個別に記述している。

この1点を解消するだけで、コード量が約23%削減され、新しいレジスタの追加も3〜4行で完結する保守性の高い構造になる。
