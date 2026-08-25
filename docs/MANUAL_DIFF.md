# BT08M-RS485 製造元マニュアルとの差分分析

> [!CAUTION]
> **【2026-08-25 注記】本資料は歴史的経緯の記録として残しています。以下の2点に注意してください。**
>
> 1. 本文中で Surertech を「製造元」と断定していますが、これは仕様・レジスタマップ・実機挙動の一致からの**推測**であり、確証はありません(最新の位置づけは [PROTOCOL.md](PROTOCOL.md) 冒頭を参照)。
> 2. **§7「距離値レジスタのFC差異」の記述は誤りです。**
> V3.0マニュアルの距離読み出しコマンド例(§5.2 例(1))とクイックテスト(§6: `01 04 00 00 00 01 31 CA`)は**いずれも FC04 (Read Input Registers)** を使用しています。「マニュアル例が FC03」というのは誤読でした。距離読み出しの正式FCは **0x04** であり、実機 V3.1 の動作とも一致します。
> 最新の正確なプロトコル仕様は [PROTOCOL.md](PROTOCOL.md) を参照してください。

> **対象マニュアル**: BT08M-RS485 Specification V3.0（南京抒微智能科技有限公司 / Surertech）
> **比較対象**: Siman SDF-04D マニュアル (202511版) および現行ライブラリ [`SDF04D.h`](file:///C:/Users/ryota/Documents/Arduino/libraries/Siman_SDF-04D_RS485_Arduino/src/SDF04D.h)
> **作成日**: 2026-07-07

---

## 1. 製品の正体 — SDF-04D は BT08M-RS485 の OEM 製品

| 項目 | Siman SDF-04D | Surertech BT08M-RS485 |
| :--- | :--- | :--- |
| **販売元** | Siman (www.siman.asia) | 南京抒微智能科技有限公司 (www.surertech.com) |
| **役割** | OEMブランド（再販） | **製造元（設計・製造）** |
| **型番** | SDF-04D / SDF04-R | BT08M-RS485 |
| **マニュアルバージョン** | 202511版（英訳、表記揺れ多数） | **Specification V3.0**（製造元正式仕様） |

> [!IMPORTANT]
> Siman SDF-04D として販売されているセンサの製造元は **南京抒微智能科技有限公司（Surertech）** であり、その正式型番は **BT08M-RS485** です。Siman のマニュアルはこの製造元仕様を翻訳・再構成したものですが、翻訳漏れ・レジスタ入れ替え・スペック値の相違が複数存在します。今後はBT08M-RS485 Specification V3.0 を正規リファレンスとして扱うべきです。

---

## 2. 主要パラメータの差分

| パラメータ | SDF-04D マニュアル | BT08M-RS485 V3.0 | 備考 |
| :--- | :--- | :--- | :--- |
| レーザークラス | Class 1 / Class 2（表記揺れ） | **Class 1** | V3.0では Class 1 に統一 |
| 中心波長 | 660nm | **660nm（可視光）** | 一致 |
| 測定範囲 | 0.05m〜4m | **0.05m〜4m**（80%反射率） | 一致。V3.0は10%反射率条件も明記 |
| 測定周波数 | 1Hz〜1kHz（デフォルト100Hz） | **1000Hz** | V3.0は最大値のみ記載 |
| 精度 | ±5mm | **±5mm (2σ)** | V3.0は統計条件を明記 |
| 供給電圧 | 9-30V / 10-30V / 12-30V（表記揺れ） | **9-30V DC** | V3.0で統一 |
| 平均電流 | 25mA@24VDC | **20mA@24VDC** | 差異あり |
| 消費電力 | 0.6W以下 | **0.5W** | 差異あり |
| 重量 | 記載なし | **90g** | V3.0で追加情報 |
| ケーブル | 記載なし | **0.2mm² 4芯PVC, 2m** | V3.0で追加情報 |

---

## 3. ピン定義の比較

両マニュアルのピン定義は一致しています。

| ピン | BT08M-RS485 V3.0 | SDF-04D | 一致 |
| :---: | :--- | :--- | :---: |
| 1 | 9-30V DC（茶） | 9-30V（茶） | ✅ |
| 2 | GND（青） | GND（青） | ✅ |
| 3 | 485B（黒） | 485B（黒） | ✅ |
| 4 | 485A（白） | 485A（白） | ✅ |

---

## 4. レジスタマップの差分（最重要）

### 4.1 完全なレジスタマップ比較

| アドレス | BT08M-RS485 V3.0 | 現行ライブラリ (SDF04D.h) | 差異 |
| :---: | :--- | :--- | :---: |
| `0x0000` | 距離値 (mm)。範囲外=65535。読み取り専用 | `REG_DISTANCE` — FC04読み出し | ✅ 一致 |
| `0x0001` | ボーレート（値÷100）。R/W | `REG_BAUD_RATE` — FC03/FC06 | ✅ 一致 |
| `0x0002` | スレーブアドレス (1-247)。R/W | `REG_SLAVE_ADDRESS` — FC03/FC06 | ✅ 一致 |
| `0x0003` | 予約 | （定義なし） | ✅ 一致 |
| `0x0004` | ソフトウェアバージョン (2B)。読み取り専用 | `REG_SOFTWARE_VERSION` — FC03 | ✅ 一致 |
| `0x0005` | シリアル番号 **上位2バイト** | `REG_SERIAL_NUMBER` — FC03, **2レジスタ読み出し** | ⚠️ **不足** |
| `0x0006` | シリアル番号 **中位2バイト** | （読み出し対象外） | ❌ **欠落** |
| `0x0007` | シリアル番号 **下位2バイト** | （読み出し対象外） | ❌ **欠落** |
| `0x000F` | 工場出荷リセット (0x01書き込み)。書き込み専用 | `REG_FACTORY_RESET` — FC06 | ✅ 一致 |

> [!WARNING]
> 現行ライブラリの `REG_DISTANCE` は **FC04（入力レジスタ読み出し）** を使用していますが、BT08M-RS485 V3.0 マニュアルのコマンド例では **FC03（保持レジスタ読み出し）** を使用しています。現状の実機（V3.1ファームウェア）では FC04 で正常に動作していますが、マニュアル上の正式仕様は FC03 である点に注意が必要です。

### 4.2 シリアル番号の重大な差異

これが最も影響の大きい差分です。

```
【BT08M-RS485 V3.0 の仕様】
  シリアル番号 = 6バイト（48ビット）、ビッグエンディアン
  格納先: 3レジスタ (0x0005, 0x0006, 0x0007)
  
  読み出しコマンド例:
    TX: XX 03 00 05 00 03 CRC_L CRC_H
    RX: XX 03 06 [B1 B2] [B3 B4] [B5 B6] CRC_L CRC_H
                  ↑0x0005  ↑0x0006  ↑0x0007
```

```
【現行ライブラリ (SDF04D.h) の実装】
  シリアル番号 = 4バイト（32ビット）
  格納先: 2レジスタ (0x0005, 0x0006のみ)
  
  readSerialNumber():  registerCount=2, data[4]  → 上位4バイトのみ取得
  readModuleInfo():    0x0004から3レジスタ = version(2B) + serial(4B) → 上位4バイトのみ
```

```diff
 // 現行コード (SDF04D.h L297-305)
 int64_t readSerialNumber() {
-    sendModbusReadRequest(_slaveAddress, REG_SERIAL_NUMBER, 2);
-    uint8_t data[4];
-    if (receiveModbusResponse(_slaveAddress, REG_SERIAL_NUMBER, data, 4, 300)) {
-      return (static_cast<uint32_t>(data[0]) << 24) | (static_cast<uint32_t>(data[1]) << 16) | (static_cast<uint32_t>(data[2]) << 8) | data[3];
+    sendModbusReadRequest(_slaveAddress, REG_SERIAL_NUMBER, 3);
+    uint8_t data[6];
+    if (receiveModbusResponse(_slaveAddress, REG_SERIAL_NUMBER, data, 6, 300)) {
+      return (static_cast<uint64_t>(data[0]) << 40) | (static_cast<uint64_t>(data[1]) << 32) |
+             (static_cast<uint64_t>(data[2]) << 24) | (static_cast<uint64_t>(data[3]) << 16) |
+             (static_cast<uint64_t>(data[4]) << 8)  | data[5];
     }
     return -1;
   }
```

```diff
 // 現行コード (SDF04D.h L313-323)
-  bool readModuleInfo(uint16_t &version, uint32_t &serialNumber) {
-    sendModbusReadRequest(_slaveAddress, REG_SOFTWARE_VERSION, 3);
-    uint8_t data[6];
-    if (receiveModbusResponse(_slaveAddress, REG_SOFTWARE_VERSION, data, 6, 300)) {
+  bool readModuleInfo(uint16_t &version, uint64_t &serialNumber) {
+    sendModbusReadRequest(_slaveAddress, REG_SOFTWARE_VERSION, 4);  // 0x0004〜0x0007 = 4レジスタ
+    uint8_t data[8];  // version(2B) + serial(6B) = 8B
+    if (receiveModbusResponse(_slaveAddress, REG_SOFTWARE_VERSION, data, 8, 300)) {
       version = (data[0] << 8) | data[1];
-      serialNumber = (static_cast<uint32_t>(data[2]) << 24) | ...;
+      serialNumber = (static_cast<uint64_t>(data[2]) << 40) | (static_cast<uint64_t>(data[3]) << 32) |
+                     (static_cast<uint64_t>(data[4]) << 24) | (static_cast<uint64_t>(data[5]) << 16) |
+                     (static_cast<uint64_t>(data[6]) << 8)  | data[7];
       return true;
     }
     return false;
   }
```

> [!CAUTION]
> `readModuleInfo` の `serialNumber` パラメータ型を `uint32_t` → `uint64_t` に変更すると **API破壊的変更** となります。既存スケッチの再コンパイルが必要になるため、マイナーバージョンアップとして扱い、CHANGELOG / README に明記する必要があります。

---

## 5. ボーレートの差分

### 5.1 サポート値の比較

| ボーレート (bps) | V3.0 レジスタ定義表 | V3.0 使用例 | 現行ライブラリ BaudRate enum | 実機V3.1動作 |
| :--- | :---: | :---: | :---: | :---: |
| 9,600 | ✅ | ✅ | ✅ `BAUD_9600` | ✅ |
| 19,200 | ✅ | ✅ | ✅ `BAUD_19200` | ✅ |
| **38,400** | ✅ | ❌ | ❌ **未定義** | ❓ 未検証 |
| **57,600** | ✅ | ❌ | ❌ **未定義** | ❓ 未検証 |
| 115,200 | ✅ | ✅ | ✅ `BAUD_115200` | ✅ |
| 230,400 | ✅ | ✅ | ✅ `BAUD_230400` | ✅ |
| 256,000 | ✅ | ✅ | ✅ `BAUD_256000` | ✅ |
| **460,800** | ❌ 表に記載なし | ✅ 使用例に記載あり | ✅ `BAUD_460800` | ❌ 無視される |

### 5.2 分析

- **38,400 / 57,600 bps**: V3.0のレジスタ定義表には明記されているが、使用例には現れず、現行ライブラリにも未定義。実機での動作検証が必要。
- **460,800 bps**: V3.0のレジスタ定義表には**記載なし**だが、使用例セクションには記載あり（表記揺れ）。実機V3.1では書き込み要求が無視されることが確認済み。

### 5.3 修正案

```diff
 enum class BaudRate : uint16_t {
   BAUD_9600 = 96,
   BAUD_19200 = 192,
+  BAUD_38400 = 384,    // 38400 bps — BT08M-RS485 V3.0で定義。要実機検証
+  BAUD_57600 = 576,    // 57600 bps — BT08M-RS485 V3.0で定義。要実機検証
   BAUD_115200 = 1152,
   BAUD_230400 = 2304,
   BAUD_256000 = 2560,
   BAUD_460800 = 4608   // 実機V3.1では設定不可。互換性のため残置
 };
```

---

## 6. 設定の永続化と反映タイミング

### 6.1 マニュアル記載の比較

| 観点 | SDF-04D マニュアル (202511) | BT08M-RS485 V3.0 | 現行ライブラリのコメント |
| :--- | :--- | :--- | :--- |
| 反映タイミング | 明確な記述なし | **即座に反映** ("take effect immediately") | ⚠️ 混在（下記参照） |
| 電源OFF保持 | 明確な記述なし | **電源を切っても保持** ("saved even after power failure") | 一部に「電源再投入が必要」の記述あり |

### 6.2 現行コード内のコメント不整合

現行ライブラリ内で、設定反映に関するコメントが **2箇所で矛盾** しています。

**✅ 正しい記述** ([SDF04D.h L205-206](file:///C:/Users/ryota/Documents/Arduino/libraries/Siman_SDF-04D_RS485_Arduino/src/SDF04D.h#L205-L206)):
```cpp
// setBaudRate(BaudRate baud) の docstring:
// 注意: 設定値は書き込み完了後に即座に適用・反映されます（電源の再投入は不要です）。
```

**❌ 誤った記述** ([SDF04D.h L226](file:///C:/Users/ryota/Documents/Arduino/libraries/Siman_SDF-04D_RS485_Arduino/src/SDF04D.h#L226)):
```cpp
// setBaudRate(uint32_t newBaudRate) の docstring:
// 注意: 設定値の適用・反映には、書き込み完了後にセンサの「電源再投入（再起動）」が必要です。
```

> [!NOTE]
> BT08M-RS485 V3.0 マニュアルの原文:
> *"commands take effect immediately upon successful configuration and are saved even after power failure"*
>
> 正しい動作: 設定変更は **即座に反映** され、**電源を切っても保持** されます。L226 のコメントは誤りであり修正が必要です。

---

## 7. ファンクションコード（FC）に関する注意点

| レジスタ | BT08M-RS485 V3.0 のコマンド例 | 現行ライブラリの実装 | 備考 |
| :--- | :---: | :---: | :--- |
| 距離値 (0x0000) | **FC03** (Read Holding) | **FC04** (Read Input) | 実機V3.1では FC04 で動作確認済み |
| ボーレート (0x0001) | FC03 / FC06 | FC03 / FC06 | 一致 |
| アドレス (0x0002) | FC03 / FC06 | FC03 / FC06 | 一致 |
| バージョン (0x0004) | FC03 | FC03 | 一致 |
| シリアル番号 (0x0005-0x0007) | FC03 | FC03 | 一致 |
| リセット (0x000F) | FC06 | FC06 | 一致 |

距離値レジスタの FC 差異については、実機で両方のFCが動作する可能性がありますが、製造元マニュアルに合わせるなら FC03 への変更を検討すべきです。ただし、既存の動作実績（FC04）を考慮し、慎重な判断が求められます。

---

## 8. ライブラリへの修正提案一覧

### 🔴 優先度: 高（データ欠損に直結）

| # | 対象 | 現状 | 修正内容 |
| :---: | :--- | :--- | :--- |
| 1 | `readSerialNumber()` | 2レジスタ(4B)読み出し | **3レジスタ(6B)読み出し**に変更。戻り値は `int64_t` のまま（48ビット収容可能） |
| 2 | `readModuleInfo()` | version(2B)+serial(4B)=3レジスタ | **version(2B)+serial(6B)=4レジスタ**に変更。`serialNumber`型を`uint64_t`に変更（**API破壊的変更**） |

### 🟡 優先度: 中（正確性・網羅性）

| # | 対象 | 現状 | 修正内容 |
| :---: | :--- | :--- | :--- |
| 3 | `BaudRate` enum | 38400/57600 が未定義 | `BAUD_38400 = 384` / `BAUD_57600 = 576` を追加（実機検証後に正式サポート判断） |
| 4 | `setBaudRate(uint32_t)` docstring (L226) | 「電源再投入が必要」と誤記 | 「即座に反映、電源OFF後も保持」に修正 |
| 5 | `setBaudRate(uint32_t)` switch文 | 38400/57600 の case なし | case 追加（#3 と連動） |

### 🟢 優先度: 低（将来的な改善）

| # | 対象 | 現状 | 修正内容 |
| :---: | :--- | :--- | :--- |
| 6 | `REG_DISTANCE` の FC | FC04 (Read Input) | FC03 (Read Holding) への変更を**検討**（実機で両FC対応確認後） |
| 7 | README.md | 「シリアル番号: 4バイト値」と記載 | 「シリアル番号: 6バイト値（48ビット）」に修正 |
| 8 | README.md | 製造元情報なし | Surertech BT08M-RS485 が製造元であることを追記 |
| 9 | README.md ボーレート一覧 | 38400/57600 なし | 検証状況に応じて追記 |

---

## 9. マニュアルドキュメント更新履歴

BT08M-RS485 Specification の改版履歴（マニュアル内記載に基づく推定）:

| バージョン | 主な内容 |
| :--- | :--- |
| **V1.0** | 初版リリース。基本仕様とレジスタ定義 |
| **V2.0** | 改訂版。仕様パラメータの更新 |
| **V3.0** | 現行版。レジスタマップの詳細化、シリアル番号を3レジスタ(6B)と明記、ボーレート一覧の拡充 |

> [!NOTE]
> Siman の SDF-04D マニュアル (202511版) がどのバージョンの BT08M-RS485 仕様に基づいているかは不明ですが、レジスタアドレスの入れ替え（ボーレートとスレーブアドレス）やシリアル番号のバイト数の相違から、古いバージョンまたは独自に再構成された可能性が高いと考えられます。

---

## 10. 参考資料

| 資料 | パス / URL |
| :--- | :--- |
| BT08M-RS485 Specification V3.0 (PDF) | [Surertech_BT08M-RS485.pdf](file:///C:/Users/ryota/Documents/Arduino/libraries/Siman_SDF-04D_RS485_Arduino/Surertech_BT08M-RS485.pdf) |
| SDF-04D マニュアル 202511版 (PDF) | [SDF-04D_Manual_202511.pdf](file:///C:/Users/ryota/Documents/Arduino/libraries/Siman_SDF-04D_RS485_Arduino/SDF-04D_Manual_202511.pdf) |
| 現行ライブラリヘッダ | [SDF04D.h](file:///C:/Users/ryota/Documents/Arduino/libraries/Siman_SDF-04D_RS485_Arduino/src/SDF04D.h) |
| 製造元 Web サイト | [www.surertech.com](http://www.surertech.com) |
| Siman 製品ページ | [www.siman.asia](https://www.siman.asia/en/index.php?c=show&id=134) |
