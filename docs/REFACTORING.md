# SDF-04D Modbus ライブラリ 評価 & リファクタリング提案

## 1. 総合評価

| 項目 | 評価 | コメント |
|:---|:---:|:---|
| **機能網羅性** | ⭐⭐⭐⭐⭐ | センサの全レジスタに対応。同期/非同期の両読み出しをサポート |
| **API設計** | ⭐⭐⭐⭐ | 直感的で使いやすい。`RegDef` による宣言的なレジスタ定義は良設計 |
| **コード品質** | ⭐⭐⭐ | 動作するが、構造面で改善の余地あり |
| **保守性** | ⭐⭐⭐ | ヘッダオンリー構成は簡潔だが、テスト困難 |
| **堅牢性** | ⭐⭐⭐ | エラーハンドリングは基本的にカバーしているが、エラー詳細が不透明 |
| **ドキュメント** | ⭐⭐⭐⭐⭐ | コメント・README ともに非常に充実 |

### 良い点
- `RegDef` 構造体 + `constexpr` レジスタ定義のパターンが優秀。レジスタのアドレスとFC権限を一元管理しており、不正アクセスをコンパイル時に防げる
- 非同期（ノンブロッキング）API と同期（ブロッキング）API の両立
- `Stream&` による DI で `HardwareSerial` / `SoftwareSerial` / `SerialPIO` のすべてに対応
- `BaudRate` 列挙型での型安全な速度設定
- 日本語コメントの質が高く、実務上の注意点（マニュアルとの差異など）まで記載されている
- 旧実装 (`SDF04D_old.h`) からの改善が的確

---

## 2. 検出された問題点

### 🔴 深刻度: 高

#### P1. ヘッダオンリー実装の全メソッドインライン定義
`src/SDF04D.h` — 571行がすべて1つの `.h` ファイルに収まっている。

**問題:**
- 複数の `.cpp` / `.ino` からインクルードすると ODR 違反（多重定義）のリスク
- Arduino 環境では通常問題にならないが、ライブラリとしての汎用性が低下
- IDE のインテリセンスやリファクタリングツールとの相性が悪い

**対策:** `.h` / `.cpp` 分離（[リファクタリング案 R1](#r1-hcpp-分離) 参照）

---

#### P2. エラー情報の欠落 — サイレント失敗
同期メソッド群（`readBaudRate()`, `readSoftwareVersion()` 等）の戻り値が `-1` のみで、失敗原因（タイムアウト / CRC破損 / 例外応答）が区別できない。

```cpp
// 現在：失敗原因が不明
int32_t readBaudRate() {
    ...
    return -1;  // タイムアウト? CRC? 例外?
}
```

**影響:** デバッグ時にユーザーが問題の切り分けに苦労する。

---

#### P3. `receiveModbusResponseRaw` のアライメントループで `memmove` 不使用
`src/SDF04D.h` L480, L488 — 手動 for ループによるバッファシフトが2箇所で重複。

```cpp
for (uint8_t i = 1; i < rxIdx; i++) rxBuf[i - 1] = rxBuf[i];
```

**問題:**
- `memmove` と等価な処理を手動実装しており冗長
- 同じパターンが `alignRxBuffer` / `shiftRxBuffer` と合わせて計3箇所に散在

---

#### P4. `readDistanceBlocking` でのタイムアウト二重管理
`src/SDF04D.h` L155-L178 — `_timeoutMs` を一時退避・復元するパターンは fragile。

```cpp
uint32_t prevTimeout = _timeoutMs;
_timeoutMs = timeoutMs;
...
_timeoutMs = prevTimeout;
```

**問題:**
- 例外安全でない（Arduino に例外はないが設計上の問題）
- `_timeoutMs` は非同期 API の内部状態であり、同期 API が書き換えるべきではない

---

### 🟡 深刻度: 中

#### P5. マジックナンバーの散在

| 箇所 | マジックナンバー | 意味 |
|:---|:---|:---|
| L63 | `115200` | デフォルトボーレート |
| L128 | `0x02` | データバイト数 |
| L336 | `1` | 初期化後のデフォルトアドレス |
| L444 | `50` | エコーバック待ちμs |
| L460 | `8`, `5` | フレーム長の即値計算 |

---

#### P6. バッファサイズのハードコーディング
`_rxBuffer[64]`, `_lastTxBuffer[64]`, `_lastRxBuffer[64]`, `rxBuf[32]` — サイズが分散しており、整合性の保証がない。

---

#### P7. `_currentBaudRate` の不完全な同期
- コンストラクタで `115200` に初期化されるが、実際の初期ボーレートがそうとは限らない
- `readBaudRate()` 成功時に `_currentBaudRate` を更新していない
- `factoryReset()` 時に `_currentBaudRate` を `115200` にリセットしていない

---

#### P8. `getDistanceProcess` 内の状態遷移の不整合
L108-L110 — バッファオーバーフロー時に `_state = STATE_IDLE` に戻してから `STATE_ERROR_RESPONSE` を返すが、次回 `getDistanceProcess` を呼ぶと `STATE_IDLE` 判定で早期リターンし、ユーザーがエラーを見逃す可能性がある。

---

#### P9. デバッグバッファ (`_lastTx/RxBuffer`) が常に有効
デバッグ用途の `_lastTxBuffer[64]` + `_lastRxBuffer[64]` = **128バイト**のRAM消費が常時発生。Arduino Uno (2KB RAM) では無視できない。

---

### 🟢 深刻度: 低

#### P10. `static constexpr` のリンケージ
C++11 では `static constexpr` メンバにアドレスを取ると未定義参照エラーの可能性がある（C++17 では暗黙 inline で解決）。Arduino 環境の GCC バージョンによっては問題になりうる。

#### P11. `SDF04D_old.h` が src/ に残存
旧実装ファイルがライブラリのソースディレクトリに残っており、一部の IDE やビルドシステムで意図しないインクルードの可能性がある。

#### P12. `calculateCRC` が `const` でない
インスタンスの状態を変更しないメソッドだが `const` 修飾されていない（`static` でもよい）。

---

## 3. リファクタリング提案

### R1. `.h` / `.cpp` 分離

**目的:** コンパイル単位の分離、ODR 安全性、IDE サポート向上

```
src/
├── SDF04D.h          ← クラス宣言 + inline 小メソッド
└── SDF04D.cpp        ← 実装 (Modbus I/O, CRC, パーサ)
```

> [!TIP]
> `.h` に残すべきメソッド: `begin()`, ゲッター群, `enum` / `struct` 定義
> `.cpp` に移動すべきメソッド: `sendModbusFrame`, `receiveModbusResponseRaw`, `getDistanceProcess`, `calculateCRC` 等

---

### R2. 構造化エラー型の導入

**目的:** 失敗原因の透過性を向上し、デバッグを容易にする

```cpp
struct Result {
    enum Status : uint8_t {
        OK,
        ERR_TIMEOUT,
        ERR_CRC,
        ERR_EXCEPTION,    // Modbus 例外応答
        ERR_OVERFLOW,     // バッファオーバーフロー
        ERR_INVALID_PARAM // パラメータ不正
    };
    Status status;
    uint16_t value;       // OK 時の値（距離, バージョン等）

    explicit operator bool() const { return status == OK; }
};

// 使用例:
Result r = sensor.readDistance();
if (r) {
    Serial.println(r.value);
} else {
    Serial.print("Error: ");
    Serial.println(r.status);  // 失敗原因が明確
}
```

> [!IMPORTANT]
> 既存APIとの後方互換性を維持する場合は、Result 版メソッドを別名で追加し、既存メソッドは内部で Result 版を呼ぶラッパーとして残す戦略が有効です。

---

### R3. バッファ管理の一元化

**目的:** バッファサイズの一貫性確保、RAM 使用量の最適化

```cpp
private:
    // バッファサイズ定数の一元定義
    static constexpr uint8_t FRAME_BUFFER_SIZE = 32;   // Modbus RTU の最大フレーム長に合わせる
    static constexpr uint8_t MAX_RESPONSE_SIZE = 32;

    uint8_t _rxBuffer[FRAME_BUFFER_SIZE];

#ifdef SDF04D_DEBUG
    uint8_t _lastTxBuffer[FRAME_BUFFER_SIZE];   // デバッグ時のみ確保
    uint8_t _lastTxLength;
    uint8_t _lastRxBuffer[FRAME_BUFFER_SIZE];
    uint8_t _lastRxLength;
#endif
```

> [!TIP]
> このセンサが使用するレジスタ数は最大3（`readModuleInfo` の6バイト）なので、受信バッファは **32バイト** で十分です。現在の64バイトは過剰です。

---

### R4. タイムアウト管理の改善

**目的:** 非同期 API の内部状態を同期 API が汚染しない設計

```cpp
// 改善案: ブロッキング関数は独自にタイムアウトを管理
int32_t readDistanceBlocking(uint32_t timeoutMs = 200) {
    _rxIndex = 0;
    _state = STATE_WAITING;
    _queryTime = millis();

    sendModbusReadRequest(_slaveAddress, REG_DISTANCE, 1);

    uint16_t distance = 0xFFFF;
    uint32_t startTime = millis();

    while (millis() - startTime < timeoutMs) {
        // _timeoutMs を書き換えず、ローカルで判定
        State st = processResponse(distance, timeoutMs);
        if (st == STATE_SUCCESS) return distance;
        if (st != STATE_WAITING) return -1;
        delay(1);
    }
    _state = STATE_IDLE;
    return -1;
}
```

---

### R5. バッファシフトの共通化と最適化

**目的:** 重複コードの排除、`memmove` による安全性と効率の向上

```cpp
// 汎用シフトヘルパー（staticメソッドとして定義）
static void shiftBuffer(uint8_t* buf, uint8_t& length) {
    if (length > 0) {
        memmove(buf, buf + 1, --length);
    }
}
```

**適用箇所:**
- `alignRxBuffer` / `shiftRxBuffer` の統合
- `receiveModbusResponseRaw` 内のアライメントループ

---

### R6. 定数のシンボル化

**目的:** マジックナンバーの排除

```cpp
static constexpr uint32_t DEFAULT_BAUD_RATE = 115200;
static constexpr uint8_t  DEFAULT_SLAVE_ADDRESS = 0x01;
static constexpr uint8_t  BROADCAST_ADDRESS = 0xFF;
static constexpr uint16_t FACTORY_RESET_COMMAND = 0x0001;
static constexpr uint16_t DISTANCE_ERROR_VALUE = 0xFFFF;
static constexpr uint32_t ECHO_WAIT_US = 50;
static constexpr uint8_t  MODBUS_EXCEPTION_BIT = 0x80;

// Modbus フレームサイズ
static constexpr uint8_t  REQUEST_FRAME_SIZE = 8;
static constexpr uint8_t  EXCEPTION_FRAME_SIZE = 5;
static constexpr uint8_t  WRITE_RESPONSE_FRAME_SIZE = 8;
static constexpr uint8_t  CRC_SIZE = 2;
static constexpr uint8_t  HEADER_SIZE = 3;  // addr + FC + byteCount
```

---

### R7. `_currentBaudRate` の整合性修正

**目的:** キャッシュ値の信頼性向上

```diff
  int32_t readBaudRate() {
      sendModbusReadRequest(_slaveAddress, REG_BAUD_RATE, 1);
      uint8_t data[2];
      if (receiveModbusResponse(_slaveAddress, REG_BAUD_RATE, data, 2, 300)) {
          uint16_t val = (data[0] << 8) | data[1];
-         return static_cast<int32_t>(val) * 100;
+         _currentBaudRate = static_cast<uint32_t>(val) * 100;
+         return static_cast<int32_t>(_currentBaudRate);
      }
      return -1;
  }

  bool factoryReset() {
      ...
      if (...) {
          delay(500);
          _slaveAddress = 1;
+         _currentBaudRate = DEFAULT_BAUD_RATE;
          return true;
      }
      ...
  }
```

---

### R8. `calculateCRC` の `static` 化

**目的:** インスタンス非依存であることを明示、テスト容易性の向上

```diff
- uint16_t calculateCRC(const uint8_t *data, uint16_t length) {
+ static uint16_t calculateCRC(const uint8_t *data, uint16_t length) {
```

> [!NOTE]
> `static` にすることで、ユニットテスト時にインスタンス生成なしで CRC 計算の正当性を検証可能になります。さらに `public` に昇格させれば、上位アプリケーション側で独自のフレーム構築にも再利用できます。

---

### R9. `SDF04D_old.h` の削除

**目的:** ソースディレクトリのクリーンアップ

```diff
 src/
   SDF04D.h
-  SDF04D_old.h       ← 削除（必要なら git 履歴で参照可能）
```

---

### R10. CRC ルックアップテーブル化（オプション）

**目的:** 高速測距（1kHz）時のCRC計算ボトルネック回避

> [!WARNING]
> ルックアップテーブルは **512バイト** の Flash（`PROGMEM`）を消費します。ATmega328P（32KB Flash）では問題ありませんが、ATtiny 系では検討が必要です。コンパイルスイッチで切り替え可能にするのが理想です。

```cpp
#ifdef SDF04D_CRC_TABLE
// 256エントリ × 2バイト = 512バイト (PROGMEM)
static const uint16_t PROGMEM crcTable[256] = { ... };

static uint16_t calculateCRC(const uint8_t *data, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        uint8_t idx = crc ^ data[i];
        crc = (crc >> 8) ^ pgm_read_word(&crcTable[idx]);
    }
    return crc;
}
#else
// 現在のビット演算版（コンパクト）
static uint16_t calculateCRC(const uint8_t *data, uint16_t length) { ... }
#endif
```

---

## 4. 優先度マトリクス

| 優先度 | 提案 | 工数 | 効果 | 互換性への影響 |
|:---:|:---|:---:|:---:|:---:|
| 🔴 **即時** | R6: 定数のシンボル化 | 小 | 中 | なし |
| 🔴 **即時** | R7: `_currentBaudRate` 整合性修正 | 小 | 中 | なし |
| 🔴 **即時** | R8: `calculateCRC` の static 化 | 極小 | 小 | なし |
| 🔴 **即時** | R9: `SDF04D_old.h` 削除 | 極小 | 小 | なし |
| 🟡 **次期** | R1: `.h` / `.cpp` 分離 | 中 | 大 | なし |
| 🟡 **次期** | R3: バッファ管理の一元化 | 小 | 中 | なし |
| 🟡 **次期** | R4: タイムアウト管理改善 | 小 | 中 | なし |
| 🟡 **次期** | R5: バッファシフト共通化 | 小 | 小 | なし |
| 🟢 **将来** | R2: 構造化エラー型 | 中 | 大 | 追加API（既存は非破壊で維持可能） |
| 🟢 **将来** | R10: CRC テーブル化 | 中 | 中 | コンパイルスイッチで切替 |

---

## 5. リファクタリング後の理想的なファイル構成

```
src/
├── SDF04D.h              ← クラス宣言・enum・constexpr 定数・inline ゲッター
├── SDF04D.cpp            ← Modbus I/O 実装
└── SDF04D_Result.h       ← (将来) Result 型定義
```

---

## 6. 旧実装 (`SDF04D_old.h`) からの改善点の評価

現行版は旧版から以下の改善がなされており、リファクタリングの方向性は正しいことを確認：

| 改善点 | 旧版 | 現行版 | 評価 |
|:---|:---|:---|:---:|
| レジスタ定義 | マジックナンバー直書き (`0x0002`, `0x03`) | `RegDef` + `constexpr` で宣言的定義 | ✅ 優秀 |
| FC 管理 | 個別関数 (`sendReadHolding`, `sendWriteSingle`) | `RegDef.readFC` / `writeFC` による統一 | ✅ 優秀 |
| 応答受信 | `receiveReadResponse` / `receiveWriteResponse` の2関数重複 | `receiveModbusResponseRaw` に統合 | ✅ 良好 |
| ボーレート追跡 | なし | `_currentBaudRate` フィールド追加 | △ 不完全（P7参照） |

---

## 7. まとめ

このライブラリは**センサ制御ライブラリとして十分に実用的**であり、特に `RegDef` パターンと充実したドキュメントは高く評価できます。

最も投資対効果の高いリファクタリングは以下の3つです：

1. **R6 + R8 + R9**（即時対応可能・低リスク）— 定数化・static化・旧ファイル削除
2. **R1**（構造的改善）— `.h`/`.cpp` 分離でプロジェクトの成長に備える
3. **R2**（API 品質向上）— 構造化エラー型でユーザー体験を劇的に改善
