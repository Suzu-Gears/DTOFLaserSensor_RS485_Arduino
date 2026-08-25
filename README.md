# DTOFLaserSensor_RS485

RS485 (Modbus RTU) 接続で**最大1kHz**の高速読み出しができる、4mクラスのDTOF(Direct Time-of-Flight)レーザー測距センサ(シングルポイントLiDAR)用 Arduino ライブラリです。

キーエンス LR-TB2000 のような産業用レーザー測距センサの**低コストな代替**として使うことを狙っています(RS485直結・1kHz・IP67)。

### LR-TB2000 と比べたときのメリット

| 観点 | Keyence LR-TB2000 (IO-Link) | 本ライブラリ対象センサ (RS485) |
| :--- | :--- | :--- |
| **マイコンとの接続** | IO-Link のため 24V 信号レベルの変換と専用トランシーバIC(またはIO-Linkマスタ)が必要で、趣味・研究用途では敷居が高い | 数百円で買える汎用RS485トランシーバモジュールで**マイコンに直結**。本ライブラリでスケッチ数行で動く |
| **価格の目安**(2026年8月時点の実勢) | 中古実勢 1.5万〜2.2万円(メルカリ/ヤフオク直近取引)、商社系の新品 2.5万〜3.8万円(メーカー直販は見積り制) | 新品 **6,000〜8,000円程度**(タオバオ等での実勢。変動あり) |
| **複数台接続** | 1マスタポートにつき1台(ポイントツーポイント) | RS485マルチドロップで**同一バスに複数台**(スレーブID 1〜247) |
| **性能面** | 産業品としての信頼性・サポート | 測定1kHz・4m・±5mm・IP67 と、用途によっては十分張り合えるスペック |

産業ラインでの信頼性・保証が必要なら本家に分がありますが、ロボコン・研究・試作のように「RS485で手軽に速い測距がほしい」場面ではこちらが圧倒的に導入しやすい構成です。

## 対応センサ

同一のModbusプロトコルで動作する、以下のOEM群(と推測される)センサモジュールに対応します。

| ブランド / 型番 | 状態 | 備考 |
| :--- | :--- | :--- |
| **Siman SDF-04D** | ✅ 実機検証済み | 開発に使用した個体(FW V3.1) |
| **Surertech BT08M-RS485** | ✅ 仕様書が実機と一致 | 仕様書 V3.0 が最も信頼できる資料([下記](#リファレンス資料)) |
| **BOJKE BLR-4000-485** | ✅ 実機で動作確認 | マニュアルは未発見 |

これらは仕様・レジスタマップ・実機挙動の一致から同一モジュールのOEM品と推測されます(確証はありません)。同系のセンサをお持ちで動作した/しなかった場合は Issue で報告歓迎です。

## 主な機能

* 同期(ブロッキング)・非同期(ノンブロッキング)両対応の距離読み出し — 非同期APIで **1kHz 読み出し可能**
* ボーレート・スレーブアドレスの設定、ブロードキャストによる自動探索(AutoScan)、ファクトリーリセット
* Arduino 標準の `Stream` ベース — `HardwareSerial` / `SoftwareSerial` / RP2040の `SerialPIO` で動作
* DE/RE 手動制御・自動方向制御トランシーバの両対応、エコーバック除去、ノイズ再同期付きパーサ
* AVR (Mega 2560) / RP2040 / ESP32 / UNO R4 でCIによるコンパイル検証、ホスト側ユニットテスト付き

## リファレンス資料

* 📘 **[通信プロトコル仕様 (docs/PROTOCOL.md)](docs/PROTOCOL.md)** — レジスタマップ・全コマンド例(CRC検算済み)・マニュアル正誤表。**開発時にPDFマニュアルを読む必要はありません**
* 同梱PDF: [Surertech BT08M-RS485 Specification V3.0](Surertech_BT08M-RS485.pdf)(**最も信頼できる資料**。実機挙動と最もよく一致) / [Siman版マニュアル](SDF-04D_Manual_202511.pdf)(誤り多数・参照非推奨)
* [Siman 製品ページ (SDF-04D)](https://www.siman.asia/en/index.php?c=show&id=134) / [Surertech 製品ページ (BT08M / Black Tortoise シリーズ)](https://en.surertech.cn/producs_5/23.html)

## センサ基本仕様

Surertech BT08M-RS485 Specification V3.0 に基づきます。

* **測定原理**: Direct Time-of-Flight (DTOF)
* **光源**: 660nm 赤色可視光レーザー (**Class 2** — 仕様書のパラメータ表には Class 1 表記もあるが誤記とみられる。Siman製品ページ・仕様書の注意書きとも Class 2。**ビームを直視しないこと**)
* **測定範囲**: 0.05m 〜 4m (反射率 10%〜80%)
* **繰り返し精度**: 5mm (精度 ±5mm @2σ)
* **測定周波数 (内部更新周期)**: 最大 1000Hz
* **動作電源**: 9V 〜 30V DC
* **消費電力**: 0.5W (平均電流 20mA @ 24VDC)
* **保護等級**: IP67

## 接続と配線

| ピン番号 | 信号名 | 配線色 | 接続先 |
| :---: | :--- | :--- | :--- |
| **1** | **9V〜30V** | 茶線 (Brown) | 外部電源のプラス極へ |
| **2** | **GND** | 青線 (Blue) | 外部電源のマイナス極へ |
| **3** | **485B** | 黒線 (Black) | RS485 B端子へ |
| **4** | **485A** | 白線 (White) | RS485 A端子へ |

*※注意: RS485は差動通信のためGND未接続でも動作することはありますが、同相電圧(コモンモード電圧)が許容範囲を超えて通信が不安定になるのを防ぐため、外部電源のマイナス極とトランシーバのGNDは共通接続することを推奨します。*

## クイックリファレンス

レジスタマップの要点(詳細は [docs/PROTOCOL.md](docs/PROTOCOL.md)):

| アドレス | 内容 | FC | 補足 |
| :---: | :--- | :---: | :--- |
| `0x0000` | 測定距離 (mm) | 04 | 測定不可・範囲外時は `65535` |
| `0x0001` | ボーレート | 03/06 | 設定値 = bps ÷ 100 |
| `0x0002` | スレーブアドレス | 03/06 | 1〜247、デフォルト `1` |
| `0x0004` | バージョン | 03 | 例: `0x0100` = V1.0 |
| `0x0005`〜`0x0007` | シリアル番号 | 03 | 6バイト (48ビット) |
| `0x000F` | ファクトリーリセット | 06 | `0x0001` 書き込みで初期化 |

* 設定変更(アドレス・ボーレート・リセット)は **ACK受信直後に即時反映**され、**電源を切っても保持**されます。
* 使用可能なボーレートは **9600 / 19200 / 38400 / 57600 / 115200 (デフォルト) / 230400 / 256000 bps** の7種類。マニュアルに記述のある 460800 bps は**実機では無視されます**。
* 1kHz 読み出しには 230400 bps 以上が必要です。

## インストールと使い方

`libraries/` フォルダに本リポジトリを配置し、`#include <DTOFLaserSensor_RS485.h>` でインクルードします。

```cpp
#include <DTOFLaserSensor_RS485.h>

DTOFLaserSensor sensor(Serial1, 1, -1);  // (シリアルポート, スレーブID, DE/REピン)

void setup() {
  Serial1.begin(115200);
  sensor.begin(115200);   // シリアル速度を渡す(エコーバック処理に使用)
}

void loop() {
  int32_t dist = sensor.readDistanceBlocking(200);
  if (dist >= 0) { /* dist mm。65535 は範囲外 */ }
}
```

## クラスAPI

```cpp
DTOFLaserSensor(Stream &serial, uint8_t slaveAddress = DTOFLaserSensor::ADDR_DEFAULT, int deRePin = -1);
```

* `serial`: `HardwareSerial` / `SoftwareSerial` / `SerialPIO` などの `Stream` インスタンス
* `slaveAddress`: 通信対象のスレーブアドレス(1〜247、または `DTOFLaserSensor::ADDR_BROADCAST`)
* `deRePin`: RS485 送受信制御 (DE/RE) ピン。自動方向制御回路がある場合は `-1`

### 初期化

* **`void begin(uint32_t serialBaud = 115200)`** — ピンモード初期化と現在のシリアル速度の通知。ポート自体の `begin()` はスケッチ側で行ってください。

### 距離測定

* **`int32_t readDistanceBlocking(uint32_t timeoutMs = 200)`** — 同期読み出し。通信失敗時 `-1`、測定不可時 `65535`
* **`void requestDistance()`** — 非同期の測定要求送信(1kHz 読み出し用)
* **`State getDistanceProcess(uint16_t &distance)`** — 非同期応答のポーリング。完了イベント(`STATE_SUCCESS` 等)は**完了した瞬間の1回だけ**返り、以降は次の要求まで `STATE_IDLE` を返します
* **`void setTimeout(uint32_t ms)`** — 非同期APIのタイムアウト設定(デフォルト 200ms)
* **`State getLastResult()`** — 非同期APIの直近の完了結果

### 設定の読み出し

* **`int32_t readBaudRate()`** / **`int32_t readSoftwareVersion()`** / **`int64_t readSerialNumber()`** — 各値の読み出し(失敗時 `-1`)
* **`bool readModuleInfo(uint16_t &version, int64_t &serialNumber)`** — バージョンとシリアル番号をまとめて取得
* **`int16_t readSlaveAddressBroadcast()`** — 1:1接続時のみ、ブロードキャスト(0xFF)で現在のIDを読み出し

### 設定の書き込み(センサへの書き込みを伴う)

* **`bool setSlaveAddress(uint8_t newAddress)`** — スレーブIDの変更。成功時は内部キャッシュも同期
* **`bool setBaudRate(uint32_t bps)`** / **`bool setBaudRate(BaudRate baud)`** — ボーレート変更。成功後はスケッチ側でポートを新速度で再初期化してください
* **`bool factoryReset()`** — 工場出荷設定(ID:1、115200bps)へリセット

### ローカル状態の操作(通信を伴わない)

* **`bool setTargetAddress(uint8_t address)`** — **通信対象IDの切り替え(キャッシュのみ変更)**。バス上の別のセンサに話しかける場合はこちらを使用(`setSlaveAddress` はセンサ自体を書き換えます)
* **`void setCurrentBaudRate(uint32_t baud)`** — スケッチ側でポート速度を変えた際にライブラリへ通知
* **`uint8_t getSlaveAddress()`** / **`uint32_t getCurrentBaudRate()`** — キャッシュ値の取得
* **`getLastTxBuffer()/getLastTxLength()/getLastRxBuffer()/getLastRxLength()`** — デバッグ用の直前送受信フレーム

## サンプルコード

* **[ReadDistance](examples/ReadDistance/ReadDistance.ino)**: 距離を10Hzで読み出す基本サンプル(工場出荷設定 ID:1, 115200bps 想定)
* **[HighSpeedRead](examples/HighSpeedRead/HighSpeedRead.ino)**: 非同期APIによる1kHz読み出しと実効サンプリングレート計測
* **[PicoPIO_HighSpeedRead](examples/PicoPIO_HighSpeedRead/PicoPIO_HighSpeedRead.ino)**: RP2040/RP2350専用。[SerialPIO](https://arduino-pico.readthedocs.io/en/latest/piouart.html) を使った1kHz読み出し
* **[AutoScan](examples/AutoScan/AutoScan.ino)**: 1:1接続で未知のセンサのID・ボーレートを自動探索
* **[AutoScan_RS485_Module](examples/AutoScan_RS485_Module/AutoScan_RS485_Module.ino)**: 汎用RS485モジュール(DE/REピン手動制御)での自動探索
* **[WriteAddress](examples/WriteAddress/WriteAddress.ino)** / **[WriteBaudRate](examples/WriteBaudRate/WriteBaudRate.ino)**: ID・ボーレートの書き込みユーティリティ
* **[InteractiveConfig](examples/InteractiveConfig/InteractiveConfig.ino)**: シリアルモニタから対話的に設定・読み出しを行うツール

このほか [extras/HardwareTest](extras/HardwareTest/HardwareTest.ino) に、プロトコル仕様の未検証項目(FC03の可否、38400/57600bps、460800の無視)を実機で一括確認する検証スケッチがあります。

## 動作確認環境

* マイコンボード: Raspberry Pi Pico (RP2040) + Waveshare Pico-2CH-RS485
* センサ: Siman SDF-04D (FW V3.1)、BOJKE BLR-4000-485
* コンパイル検証: AVR (Mega 2560) / RP2040 / ESP32 / UNO R4(CIで継続実行)

## 開発者向け

* **ホスト側ユニットテスト**: `test/host/` にCRC・フレームパーサ・同期/非同期フローのテストがあります。
  ```bash
  cd test/host && g++ -std=c++11 -Wall -Wextra -I arduino_stub -I ../../src test_protocol.cpp -o test_protocol && ./test_protocol
  ```
* **CI**: GitHub Actions で4アーキテクチャの全サンプルコンパイルとホストテストを実行します。
* **設計資料**: [docs/PROTOCOL.md](docs/PROTOCOL.md)(プロトコル仕様)、[docs/MANUAL_DIFF.md](docs/MANUAL_DIFF.md)(マニュアル差分調査の記録)、[docs/UNIVERSAL_LIBRARY_PROPOSAL.md](docs/UNIVERSAL_LIBRARY_PROPOSAL.md)(異なるレジスタマップの機種へ拡張する場合の構想)

## ライセンス

[MIT License](LICENSE)
