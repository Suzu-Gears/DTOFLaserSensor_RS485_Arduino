/**
 * @file DTOFLaserSensor_RS485.h
 * @brief RS485 (Modbus RTU) 接続・1kHz級 DTOF レーザー測距センサ用 Arduino ライブラリ
 *
 * Modbus RTU (RS485) 経由でセンサの距離読み出し・設定変更を行います。
 * プロトコル仕様の詳細は docs/PROTOCOL.md を参照してください。
 *
 * 動作確認済みセンサ(同一プロトコルのOEM群と推測):
 * - Siman SDF-04D
 * - Surertech BT08M-RS485
 * - BOJKE BLR-4000-485
 *
 * - Surertech BT08M-RS485 Specification V3.0(実機挙動と最も整合する資料)および
 *   実機 (FW V3.1) の検証結果に基づく実装。各製品間の関係(OEM)は推測
 * - HardwareSerial / SoftwareSerial / SerialPIO など Arduino の Stream 派生クラスすべてに対応
 * - DE/RE 手動制御・自動方向制御トランシーバの両対応
 */
#ifndef DTOFLASERSENSOR_RS485_H
#define DTOFLASERSENSOR_RS485_H

#include <Arduino.h>

class DTOFLaserSensor {
public:
  // 非同期(ノンブロッキング)距離測定の進捗および通信結果を表すステート
  enum State {
    STATE_IDLE,           // アイドル状態(リクエスト未送信)
    STATE_WAITING,        // センサからの応答待ち(受信中)
    STATE_SUCCESS,        // 測定成功(有効な距離データを取得完了)
    STATE_TIMEOUT,        // 応答タイムアウト(通信切断または無反応)
    STATE_ERROR_CRC,      // CRCチェック失敗(通信ノイズによるデータ破損)
    STATE_ERROR_RESPONSE  // 例外レスポンス・受信バッファ溢れ
  };

  // サポートされているボーレート設定値
  // レジスタに書き込む値は「実際のボーレート ÷ 100」(例: 115200 bps → 1152)。
  // 設定は書き込み成功後に即座に反映され、電源を切っても保持されます。
  // ※マニュアルのコマンド例に登場する 460800 は実機 (V3.1) では無視されるため定義しません
  //   (docs/PROTOCOL.md §4.1 参照)。実質の上限は 256000 bps です。
  enum class BaudRate : uint16_t {
    BAUD_9600 = 96,      // 9600 bps
    BAUD_19200 = 192,    // 19200 bps
    BAUD_38400 = 384,    // 38400 bps (レジスタ定義表に記載。実機未検証)
    BAUD_57600 = 576,    // 57600 bps (レジスタ定義表に記載。実機未検証)
    BAUD_115200 = 1152,  // 115200 bps (工場出荷デフォルト)
    BAUD_230400 = 2304,  // 230400 bps (1kHz 読み出し時の最低推奨速度)
    BAUD_256000 = 2560   // 256000 bps (実機で設定可能な上限)
  };

  // Modbus ファンクションコード
  enum class Function : uint8_t {
    NONE = 0x00,          // アクセス禁止(読み出し/書き込み不可のレジスタに使用)
    READ_HOLDING = 0x03,  // 保持レジスタ読み出し(設定パラメータ)
    READ_INPUT = 0x04,    // 入力レジスタ読み出し(距離値)
    WRITE_SINGLE = 0x06   // 単一レジスタ書き込み
  };

  // レジスタ定義(アドレス・アクセス権限・読み出しレジスタ数)
  struct RegDef {
    uint16_t address;       // レジスタアドレス
    Function readFC;        // 読み出しFC(禁止なら Function::NONE)
    Function writeFC;       // 書き込みFC(禁止なら Function::NONE)
    uint8_t registerCount;  // 読み出しレジスタ数(1レジスタ = 2バイト)
  };

  // --- 公開定数 ---
  static constexpr uint8_t ADDR_DEFAULT = 0x01;            // 工場出荷時のスレーブアドレス
  static constexpr uint8_t ADDR_BROADCAST = 0xFF;          // ブロードキャストアドレス(1:1接続時のみ)
  static constexpr uint16_t DISTANCE_INVALID = 0xFFFF;     // 測定不能・範囲外を表す距離値
  static constexpr uint32_t FACTORY_DEFAULT_BAUD = 115200; // 工場出荷時のボーレート

  // --- レジスタマップ (docs/PROTOCOL.md §4、BT08M-RS485 Specification V3.0 準拠) ---
  // 注: static constexpr データメンバではなく constexpr 関数として定義しています。
  //     C++11/14 でビルドされるコア (AVR等) では、データメンバを参照渡しするとODR-useとなり
  //     リンクエラー (undefined reference) になるためです。
  static constexpr RegDef regDistance()        { return { 0x0000, Function::READ_INPUT,   Function::NONE,         1 }; }
  static constexpr RegDef regBaudRate()        { return { 0x0001, Function::READ_HOLDING, Function::WRITE_SINGLE, 1 }; }
  static constexpr RegDef regSlaveAddress()    { return { 0x0002, Function::READ_HOLDING, Function::WRITE_SINGLE, 1 }; }
  static constexpr RegDef regSoftwareVersion() { return { 0x0004, Function::READ_HOLDING, Function::NONE,         1 }; }
  static constexpr RegDef regSerialNumber()    { return { 0x0005, Function::READ_HOLDING, Function::NONE,         3 }; }  // 6バイト
  static constexpr RegDef regFactoryReset()    { return { 0x000F, Function::NONE,         Function::WRITE_SINGLE, 0 }; }

  /**
   * @brief コンストラクタ
   * @param serial 使用するシリアルポート(HardwareSerial / SoftwareSerial / SerialPIO 等)
   * @param slaveAddress 通信対象のスレーブアドレス(1〜247、または ADDR_BROADCAST)
   * @param deRePin RS485 送信制御(DE/RE)ピン。自動方向制御トランシーバの場合は -1
   */
  DTOFLaserSensor(Stream &serial, uint8_t slaveAddress = ADDR_DEFAULT, int deRePin = -1)
    : _serial(serial), _deRePin(deRePin), _slaveAddress(slaveAddress) {}

  /**
   * @brief 初期化。DE/REピンの設定と、現在のシリアル速度の通知を行います。
   * 注意: シリアルポート自体の初期化(例: Serial1.begin(115200))はスケッチ側で事前に行ってください。
   * @param serialBaud スケッチ側で begin() したシリアルポートの速度(エコーバック除去の待ち時間計算に使用)
   */
  void begin(uint32_t serialBaud = FACTORY_DEFAULT_BAUD) {
    _currentBaudRate = serialBaud;
    if (_deRePin >= 0) {
      pinMode(_deRePin, OUTPUT);
      digitalWrite(_deRePin, LOW);  // 受信モードで初期化
    }
  }

  // =====================================================================
  //  非同期(ノンブロッキング)距離測定 API
  // =====================================================================

  /**
   * @brief 距離測定要求を送信して即座に制御を返します。
   * 結果は getDistanceProcess() をループ内でポーリングして取得します。
   * 前回の要求が未完了の場合、その要求は破棄されます。
   */
  void requestDistance() {
    _rxIndex = 0;
    _state = STATE_WAITING;
    _queryTime = millis();
    sendModbusFrame(_slaveAddress, static_cast<uint8_t>(regDistance().readFC), regDistance().address, 1);
  }

  /**
   * @brief 非同期測定の進捗をポーリングし、応答のパースと検証を行います。
   *
   * 【重要】完了イベント(STATE_SUCCESS / STATE_TIMEOUT / STATE_ERROR_*)は
   * 「完了した瞬間の呼び出しで1回だけ」返り、以降は次の requestDistance() まで
   * STATE_IDLE を返します。直近の結果は getLastResult() で参照できます。
   *
   * @param distance 測定成功時に距離(mm)が格納される参照変数
   * @return 現在のステータス
   */
  State getDistanceProcess(uint16_t &distance) {
    if (_state != STATE_WAITING) {
      return _state;
    }

    // シリアルバッファにたまっているデータを内部受信バッファへコピー
    while (_serial.available() > 0) {
      int c = _serial.read();
      if (c < 0) break;
      uint8_t b = static_cast<uint8_t>(c);
      if (_lastRxLength < kBufSize) {
        _lastRxBuffer[_lastRxLength++] = b;
      }
      if (_rxIndex < kBufSize) {
        _rxBuffer[_rxIndex++] = b;
      } else {
        return finishAsync(STATE_ERROR_RESPONSE);
      }
    }

    uint8_t fc = static_cast<uint8_t>(regDistance().readFC);
    uint8_t data[2];
    ParseResult pr = tryParseFrame(_rxBuffer, _rxIndex, _slaveAddress, fc, 2, data);

    if (pr == PARSE_OK) {
      distance = (static_cast<uint16_t>(data[0]) << 8) | data[1];
      return finishAsync(STATE_SUCCESS);
    }
    if (pr == PARSE_EXCEPTION) {
      return finishAsync(STATE_ERROR_RESPONSE);
    }

    if (millis() - _queryTime > _timeoutMs) {
      return finishAsync(STATE_TIMEOUT);
    }
    return STATE_WAITING;
  }

  /** @brief 非同期APIのタイムアウト(ms)を設定します(デフォルト 200ms)。 */
  void setTimeout(uint32_t timeoutMs) { _timeoutMs = timeoutMs; }

  /** @brief 非同期APIの直近の完了結果を返します(完了前は STATE_IDLE)。 */
  State getLastResult() const { return _lastResult; }

  // =====================================================================
  //  同期(ブロッキング)読み出し API
  // =====================================================================

  /**
   * @brief 距離を同期(ブロッキング)で読み出します。
   * @param timeoutMs 応答待ちタイムアウト(ms)
   * @return 距離(mm: 0〜65534)。測定不能・範囲外は 65535、通信失敗は -1
   */
  int32_t readDistanceBlocking(uint32_t timeoutMs = kDefaultTimeoutMs) {
    uint8_t data[2];
    if (!readReg(regDistance(), data, timeoutMs)) return -1;
    return (static_cast<int32_t>(data[0]) << 8) | data[1];
  }

  /**
   * @brief センサに設定されているボーレートを読み出します。
   * @return ボーレート(bps)。通信失敗時は -1
   */
  int32_t readBaudRate() {
    uint8_t data[2];
    if (!readReg(regBaudRate(), data)) return -1;
    uint32_t baud = (static_cast<uint32_t>(data[0]) << 8 | data[1]) * 100;
    _currentBaudRate = baud;
    return static_cast<int32_t>(baud);
  }

  /**
   * @brief ソフトウェアバージョンを読み出します。
   * @return バージョン(例: 0x0100 = V1.0)。通信失敗時は -1
   */
  int32_t readSoftwareVersion() {
    uint8_t data[2];
    if (!readReg(regSoftwareVersion(), data)) return -1;
    return (static_cast<int32_t>(data[0]) << 8) | data[1];
  }

  /**
   * @brief シリアル番号(6バイト、ビッグエンディアン)を読み出します。
   * @return 48ビットのシリアル番号。通信失敗時は -1
   */
  int64_t readSerialNumber() {
    uint8_t data[6];
    if (!readReg(regSerialNumber(), data)) return -1;
    int64_t sn = 0;
    for (uint8_t i = 0; i < 6; i++) {
      sn = (sn << 8) | data[i];
    }
    return sn;
  }

  /**
   * @brief バージョンとシリアル番号をまとめて読み出します。
   * 失敗時は参照引数を変更せずに false を返します。
   */
  bool readModuleInfo(uint16_t &version, int64_t &serialNumber) {
    int32_t ver = readSoftwareVersion();
    if (ver < 0) return false;
    int64_t sn = readSerialNumber();
    if (sn < 0) return false;
    version = static_cast<uint16_t>(ver);
    serialNumber = sn;
    return true;
  }

  /**
   * @brief 【ブロードキャスト読み出し】センサのスレーブアドレスを 0xFF 宛てで読み出します。
   * バス上にセンサが1台のみ接続されている場合専用です(複数台では応答が衝突します)。
   * 成功時、通信対象アドレス(キャッシュ)も読み出した値に更新されます。
   * @return スレーブアドレス(1〜247)。通信失敗時は -1
   */
  int16_t readSlaveAddressBroadcast() {
    uint8_t data[2];
    if (!readReg(regSlaveAddress(), data, kParamTimeoutMs, ADDR_BROADCAST)) return -1;
    uint16_t val = (static_cast<uint16_t>(data[0]) << 8) | data[1];
    if (val < 1 || val > 247) return -1;
    _slaveAddress = static_cast<uint8_t>(val);
    return static_cast<int16_t>(val);
  }

  // =====================================================================
  //  同期(ブロッキング)書き込み API
  // =====================================================================

  /**
   * @brief センサのスレーブアドレスを変更します(センサへの書き込みを伴います)。
   * 成功時、通信対象アドレス(キャッシュ)も新しい値に更新されます。
   * 設定は即時反映され、電源を切っても保持されます。
   *
   * ※通信対象を切り替えたいだけの場合はこの関数ではなく setTargetAddress() を使ってください。
   *
   * @param newAddress 新しいスレーブアドレス(1〜247)
   * @return 成功時 true
   */
  bool setSlaveAddress(uint8_t newAddress) {
    if (newAddress < 1 || newAddress > 247) return false;
    if (!writeReg(regSlaveAddress(), newAddress)) return false;
    _slaveAddress = newAddress;
    return true;
  }

  /**
   * @brief センサのボーレートを変更します(BaudRate enum 指定)。
   * ACK はセンサから旧ボーレートで返信され、その後センサが新速度に切り替わります。
   * 成功後はスケッチ側でシリアルポートを新速度で再初期化し、setCurrentBaudRate() で
   * ライブラリに通知してください(getCurrentBaudRate() が新しい値を返します)。
   * @return 成功時 true
   */
  bool setBaudRate(BaudRate baud) {
    if (!writeReg(regBaudRate(), static_cast<uint16_t>(baud))) return false;
    _currentBaudRate = static_cast<uint32_t>(baud) * 100;
    delay(200);  // センサ内部の保存・速度切り替え待ち
    return true;
  }

  /**
   * @brief センサのボーレートを bps 数値で指定して変更します。
   * 対応値: 9600, 19200, 38400, 57600, 115200, 230400, 256000
   * @return 成功時 true。非対応値の場合は通信せずに false
   */
  bool setBaudRate(uint32_t newBaudRate) {
    if (newBaudRate % 100 != 0 || newBaudRate / 100 > 0xFFFF) return false;
    uint16_t val = static_cast<uint16_t>(newBaudRate / 100);
    switch (static_cast<BaudRate>(val)) {
      case BaudRate::BAUD_9600:
      case BaudRate::BAUD_19200:
      case BaudRate::BAUD_38400:
      case BaudRate::BAUD_57600:
      case BaudRate::BAUD_115200:
      case BaudRate::BAUD_230400:
      case BaudRate::BAUD_256000:
        return setBaudRate(static_cast<BaudRate>(val));
      default:
        return false;
    }
  }

  /**
   * @brief センサを工場出荷時設定(アドレス1、115200bps)にリセットします。
   * 成功時、キャッシュ(通信対象アドレス・ボーレート)も工場出荷値に更新されます。
   * センサのボーレートが変わるため、スケッチ側でシリアルポートを 115200 bps で
   * 再初期化する必要があります。
   * @return 成功時 true
   */
  bool factoryReset() {
    if (!writeReg(regFactoryReset(), 0x0001, 500)) return false;
    delay(500);  // センサの初期化・再起動待ち
    _slaveAddress = ADDR_DEFAULT;
    _currentBaudRate = FACTORY_DEFAULT_BAUD;
    return true;
  }

  // =====================================================================
  //  ローカル状態の操作(センサとの通信を伴わない)
  // =====================================================================

  /**
   * @brief 通信対象のスレーブアドレス(ローカルキャッシュ)のみを変更します。
   * センサへの書き込みは行いません。バス上の別のセンサに切り替える場合に使います。
   * @param address 通信対象アドレス(1〜247、または ADDR_BROADCAST)
   * @return 有効なアドレスなら true
   */
  bool setTargetAddress(uint8_t address) {
    if ((address < 1 || address > 247) && address != ADDR_BROADCAST) return false;
    _slaveAddress = address;
    return true;
  }

  /**
   * @brief シリアルポートの現在の通信速度をライブラリに通知します。
   * スケッチ側で Serial1.begin() の速度を変えた場合(オートスキャン等)に呼んでください。
   * エコーバック除去の待ち時間計算に使用されます。
   */
  void setCurrentBaudRate(uint32_t baud) {
    if (baud > 0) _currentBaudRate = baud;
  }

  /** @brief 現在の通信対象スレーブアドレス(ローカルキャッシュ)を返します。 */
  uint8_t getSlaveAddress() const { return _slaveAddress; }

  /** @brief ライブラリが把握している現在の通信速度(bps)を返します。 */
  uint32_t getCurrentBaudRate() const { return _currentBaudRate; }

  // --- デバッグ用: 直前の送受信フレーム ---
  uint8_t getLastTxLength() const { return _lastTxLength; }
  const uint8_t *getLastTxBuffer() const { return _lastTxBuffer; }
  uint8_t getLastRxLength() const { return _lastRxLength; }
  const uint8_t *getLastRxBuffer() const { return _lastRxBuffer; }

  // =====================================================================
  //  低レベルユーティリティ(純粋関数。ホスト側ユニットテストからも使用)
  // =====================================================================

  /// Modbus CRC-16 を計算します(初期値 0xFFFF、多項式 0xA001)。
  static uint16_t calculateCRC(const uint8_t *data, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
      crc ^= data[i];
      for (int j = 0; j < 8; j++) {
        crc = (crc & 0x0001) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
      }
    }
    return crc;
  }

  /// data[0..payloadLen-1] の CRC が data[payloadLen..payloadLen+1] (LO, HI) と一致するか検証します。
  static bool verifyCRC(const uint8_t *data, uint8_t payloadLen) {
    uint16_t calc = calculateCRC(data, payloadLen);
    uint16_t recv = data[payloadLen] | (static_cast<uint16_t>(data[payloadLen + 1]) << 8);
    return calc == recv;
  }

  // フレームパース結果
  enum ParseResult {
    PARSE_NEED_MORE,  // フレーム未完成。受信継続が必要
    PARSE_OK,         // 正常フレームを受理(dataDest に格納済み)
    PARSE_EXCEPTION   // Modbus 例外応答を受理
  };

  /**
   * @brief 受信バッファから期待するフレームの抽出を試みます(再同期付き)。
   *
   * バッファ先頭を [slaveAddr, fc または fc|0x80] に位置合わせし、
   * - 完全な例外応答(5バイト)で CRC 一致 → PARSE_EXCEPTION
   * - 完全な正常応答で CRC・長さ一致 → データを dataDest にコピーして PARSE_OK
   * - CRC 不一致・長さ不整合 → 1バイト読み捨てて再同期を続行(ノイズ・エコー残骸への耐性)
   * - データ不足 → PARSE_NEED_MORE
   *
   * buf と length は破壊的に更新されます(消費されたバイトは取り除かれます)。
   *
   * @param expectedDataBytes 読み出し応答の期待データバイト数。FC06 の場合は無視され、
   *        8バイトのエコー応答から値2バイトを取り出します。
   */
  static ParseResult tryParseFrame(uint8_t *buf, uint8_t &length,
                                   uint8_t slaveAddr, uint8_t expectedFunc,
                                   uint8_t expectedDataBytes, uint8_t *dataDest) {
    const uint8_t exceptionFunc = expectedFunc | 0x80;
    const bool isWrite = (expectedFunc == static_cast<uint8_t>(Function::WRITE_SINGLE));
    const uint8_t expectedSize = isWrite ? 8 : (expectedDataBytes + 5);

    while (true) {
      // 先頭を [slaveAddr, expectedFunc/exceptionFunc] に位置合わせ
      while (length > 0) {
        if (buf[0] == slaveAddr) {
          if (length < 2) return PARSE_NEED_MORE;  // FC未着。受信継続
          if (buf[1] == expectedFunc || buf[1] == exceptionFunc) break;
        }
        shiftBuffer(buf, length);
      }
      if (length == 0) return PARSE_NEED_MORE;

      // 例外応答(5バイト)のチェック
      if (buf[1] == exceptionFunc) {
        if (length < 5) return PARSE_NEED_MORE;
        if (verifyCRC(buf, 3)) {
          consumeBuffer(buf, length, 5);
          return PARSE_EXCEPTION;
        }
        shiftBuffer(buf, length);  // CRC不一致 → 再同期
        continue;
      }

      // 正常応答のチェック
      if (length < expectedSize) return PARSE_NEED_MORE;
      bool crcOk = verifyCRC(buf, expectedSize - 2);
      bool lenOk = isWrite || (buf[2] == expectedDataBytes);
      if (crcOk && lenOk) {
        if (isWrite) {
          dataDest[0] = buf[4];
          dataDest[1] = buf[5];
        } else {
          for (uint8_t i = 0; i < expectedDataBytes; i++) {
            dataDest[i] = buf[3 + i];
          }
        }
        consumeBuffer(buf, length, expectedSize);
        return PARSE_OK;
      }
      shiftBuffer(buf, length);  // CRC不一致・長さ不整合 → 1バイト捨てて再同期
    }
  }

private:
  // --- タイムアウト・バッファ定数 ---
  static constexpr uint32_t kDefaultTimeoutMs = 200;  // 距離読み出しのデフォルトタイムアウト
  static constexpr uint32_t kParamTimeoutMs = 300;    // パラメータ読み書きのタイムアウト
  static constexpr uint8_t kBufSize = 32;             // 受信バッファサイズ(最大応答は11バイト)

  // =====================================================================
  //  Core I/O — 全同期操作の共通基盤
  // =====================================================================

  /**
   * @brief 汎用レジスタ読み出し(送信 → 受信 → パース)。
   * @param reg レジスタ定義(データバイト数は registerCount × 2)
   * @param dataDest 受信データ格納先(registerCount × 2 バイト以上)
   * @param overrideAddr 0以外を指定すると _slaveAddress の代わりに使用(ブロードキャスト用)
   */
  bool readReg(const RegDef &reg, uint8_t *dataDest,
               uint32_t timeoutMs = kParamTimeoutMs, uint8_t overrideAddr = 0) {
    if (reg.readFC == Function::NONE || reg.registerCount == 0) return false;
    uint8_t addr = (overrideAddr != 0) ? overrideAddr : _slaveAddress;
    uint8_t fc = static_cast<uint8_t>(reg.readFC);
    sendModbusFrame(addr, fc, reg.address, reg.registerCount);
    return receiveModbusResponse(addr, fc, dataDest, reg.registerCount * 2, timeoutMs);
  }

  /** @brief 汎用レジスタ書き込み(送信 → ACK検証)。 */
  bool writeReg(const RegDef &reg, uint16_t value, uint32_t timeoutMs = kParamTimeoutMs) {
    if (reg.writeFC == Function::NONE) return false;
    uint8_t fc = static_cast<uint8_t>(reg.writeFC);
    sendModbusFrame(_slaveAddress, fc, reg.address, value);
    uint8_t ack[2];
    return receiveModbusResponse(_slaveAddress, fc, ack, 2, timeoutMs);
  }

  /**
   * @brief DE/RE制御を伴って 8バイトの Modbus 要求フレームを送信します。
   *
   * 送信前に受信バッファの残骸をクリアし、送信後は構成に応じてエコーバックを除去します:
   * - DE/RE 手動制御時: 送信中は受信が無効なのでエコーは発生しない。flush() 後すぐ受信モードへ。
   * - 自動方向制御時: エコーが発生し得るため、最終バイトの受信完了(1バイト時間)を待って読み捨てる。
   *   センサの応答は Modbus RTU のフレーム間ギャップ(3.5キャラクタ時間)以降に始まるため、
   *   この待機で応答先頭を取りこぼすことはない。
   */
  void sendModbusFrame(uint8_t slaveAddr, uint8_t functionCode,
                       uint16_t startAddress, uint16_t valueOrCount) {
    uint8_t frame[8];
    frame[0] = slaveAddr;
    frame[1] = functionCode;
    frame[2] = (startAddress >> 8) & 0xFF;
    frame[3] = startAddress & 0xFF;
    frame[4] = (valueOrCount >> 8) & 0xFF;
    frame[5] = valueOrCount & 0xFF;
    uint16_t crc = calculateCRC(frame, 6);
    frame[6] = crc & 0xFF;
    frame[7] = (crc >> 8) & 0xFF;

    _lastTxLength = 8;
    for (uint8_t i = 0; i < 8; i++) _lastTxBuffer[i] = frame[i];
    _lastRxLength = 0;

    // 送信前に受信バッファの残骸をクリア
    while (_serial.available() > 0) { _serial.read(); }

    if (_deRePin >= 0) {
      digitalWrite(_deRePin, HIGH);  // 送信モード
      _serial.write(frame, 8);
      _serial.flush();
      digitalWrite(_deRePin, LOW);   // 応答を取りこぼさないよう直ちに受信モードへ
    } else {
      _serial.write(frame, 8);
      _serial.flush();
      // flush() 完了時点では最終バイトのエコーがまだ受信し切れていないことがあるため、
      // 1バイト時間 + マージンを待ってから読み捨てる
      delayMicroseconds(byteTimeMicros() + 50);
      while (_serial.available() > 0) { _serial.read(); }
    }
  }

  /** @brief 期待する応答をブロッキングで受信します(再同期付き)。 */
  bool receiveModbusResponse(uint8_t slaveAddr, uint8_t expectedFunc,
                             uint8_t *dataDest, uint8_t expectedDataBytes,
                             uint32_t timeoutMs) {
    uint32_t startTime = millis();
    uint8_t rxBuf[kBufSize];
    uint8_t rxIdx = 0;

    while (millis() - startTime < timeoutMs) {
      while (_serial.available() > 0 && rxIdx < kBufSize) {
        int c = _serial.read();
        if (c < 0) break;
        uint8_t b = static_cast<uint8_t>(c);
        rxBuf[rxIdx++] = b;
        if (_lastRxLength < kBufSize) { _lastRxBuffer[_lastRxLength++] = b; }
      }

      ParseResult pr = tryParseFrame(rxBuf, rxIdx, slaveAddr, expectedFunc,
                                     expectedDataBytes, dataDest);
      if (pr == PARSE_OK) return true;
      if (pr == PARSE_EXCEPTION) return false;
      delay(1);
    }
    return false;  // タイムアウト
  }

  /** @brief 現在の通信速度での1バイト(10ビット)の送信時間(µs)。 */
  uint32_t byteTimeMicros() const {
    uint32_t baud = (_currentBaudRate > 0) ? _currentBaudRate : FACTORY_DEFAULT_BAUD;
    return 10000000UL / baud + 1;
  }

  /** @brief 非同期処理の完了。結果を記録して IDLE に遷移し、そのままイベントとして返します。 */
  State finishAsync(State result) {
    _state = STATE_IDLE;
    _lastResult = result;
    return result;
  }

  /// バッファ先頭の1バイトを破棄して詰めます。
  static void shiftBuffer(uint8_t *buf, uint8_t &length) {
    for (uint8_t i = 1; i < length; i++) buf[i - 1] = buf[i];
    if (length > 0) length--;
  }

  /// バッファ先頭の n バイトを消費して詰めます。
  static void consumeBuffer(uint8_t *buf, uint8_t &length, uint8_t n) {
    if (n > length) n = length;
    for (uint8_t i = n; i < length; i++) buf[i - n] = buf[i];
    length -= n;
  }

  // =====================================================================
  //  メンバ変数
  // =====================================================================

  Stream &_serial;
  int _deRePin;
  uint8_t _slaveAddress;

  // 非同期API用ステート(同期APIは readReg/writeReg 経由で独立動作)
  State _state = STATE_IDLE;
  State _lastResult = STATE_IDLE;
  uint32_t _queryTime = 0;
  uint32_t _timeoutMs = kDefaultTimeoutMs;
  uint8_t _rxBuffer[kBufSize];
  uint8_t _rxIndex = 0;

  uint32_t _currentBaudRate = FACTORY_DEFAULT_BAUD;

  // デバッグ用: 直前の送受信フレーム記録
  uint8_t _lastTxBuffer[kBufSize];
  uint8_t _lastTxLength = 0;
  uint8_t _lastRxBuffer[kBufSize];
  uint8_t _lastRxLength = 0;
};

#endif  // DTOFLASERSENSOR_RS485_H
