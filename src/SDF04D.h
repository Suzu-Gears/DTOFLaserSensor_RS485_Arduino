#ifndef SDF04D_H
#define SDF04D_H

#include <Arduino.h>

class SDF04D {
public:
  // 非同期（ノンブロッキング）距離測定の進捗および通信結果を表すステート
  enum State {
    STATE_IDLE,           // アイドル状態（リクエスト未送信）
    STATE_WAITING,        // センサからの応答待ち（受信中）
    STATE_SUCCESS,        // 測定成功（有効な距離データを取得完了）
    STATE_TIMEOUT,        // 応答タイムアウト（通信切断または無反応）
    STATE_ERROR_CRC,      // CRCチェック失敗（通信ノイズによるデータ破損）
    STATE_ERROR_RESPONSE  // 例外・不正レスポンス受信
  };

  // サポートされているボーレート設定値の定義
  // 【重要】センサマニュアルに準拠し、レジスタに書き込む値は「実際のボーレート ÷ 100」となります（例: 115200 bps の場合は 1152 を書き込み）。
  // ※変更した設定値を反映させるには、書き込み完了後にセンサの「電源再投入（再起動）」が必要です。
  enum class BaudRate : uint16_t {
    BAUD_9600 = 96,      // 9600 bps
    BAUD_19200 = 192,    // 19200 bps
    BAUD_115200 = 1152,  // 115200 bps (初期デフォルト値)
    BAUD_230400 = 2304,  // 230400 bps (1kHzの高速読み出し時の推奨ボーレート)
    BAUD_256000 = 2560,  // 256000 bps
    BAUD_460800 = 4608   // 460800 bps
  };

  // Modbus ファンクションコード（FC）の定義
  enum class Function : uint8_t {
    NONE = 0x00,          // 未使用、またはアクセス禁止（読み出し専用レジスタの書き込み制限等に使用）
    READ_HOLDING = 0x03,  // 保持レジスタ読み出し（設定パラメータ値の読み出しに使用）
    READ_INPUT = 0x04,    // 入力レジスタ読み出し（距離などのリアルタイム測定データの読み出しに使用）
    WRITE_SINGLE = 0x06   // 単一保持レジスタ書き込み（設定パラメータ値の書き込みに使用）
  };

  // Modbusの各レジスタ仕様（アドレスと読み書きアクセス権限）を格納する構造体
  // C++ではこのように定義することで「RegDef」という新しい型名（クラスのようなもの）としてコード内で使用できます。
  struct RegDef {
    uint16_t address;  // レジスタのアドレス番号
    Function readFC;   // 読み出しに使用するファンクションコード（読み出し禁止の場合は Function::NONE）
    Function writeFC;  // 書き込みに使用するファンクションコード（書き込み禁止の場合は Function::NONE）
  };

  // レジスタ定義 { アドレス番号, 読み出しFC, 書き込みFC }
  static constexpr RegDef REG_DISTANCE = { 0x0000, Function::READ_INPUT, Function::NONE };
  static constexpr RegDef REG_BAUD_RATE = { 0x0001, Function::READ_HOLDING, Function::WRITE_SINGLE };
  static constexpr RegDef REG_SLAVE_ADDRESS = { 0x0002, Function::READ_HOLDING, Function::WRITE_SINGLE };
  static constexpr RegDef REG_SOFTWARE_VERSION = { 0x0004, Function::READ_HOLDING, Function::NONE };
  static constexpr RegDef REG_SERIAL_NUMBER = { 0x0005, Function::READ_HOLDING, Function::NONE };
  static constexpr RegDef REG_FACTORY_RESET = { 0x000F, Function::NONE, Function::WRITE_SINGLE };

  /**
   * @brief コンストラクタ
   * @param serial 使用する HardwareSerial ポートの参照（Picoの Serial1 など）
   * @param slaveAddress センサの初期Modbusスレーブアドレス（デフォルト: 0x01、書き換え時は 0x00 ブロードキャスト）
   * @param deRePin RS485の送信制御（DE/RE）ピン。省略または自動フロー制御回路付きの場合は -1 を指定
   */
  SDF04D(Stream &serial, uint8_t slaveAddress = 0x01, int deRePin = -1)
    : _serial(serial), _deRePin(deRePin), _slaveAddress(slaveAddress),
      _state(STATE_IDLE), _queryTime(0), _timeoutMs(200), _rxIndex(0),
      _lastTxLength(0), _lastRxLength(0), _currentBaudRate(115200) {}

  /**
   * @brief ライブラリの初期化処理。DE/RE制御用のピンを出力モードに設定します。
   * 注意: Serialポート自体の初期化（例: Serial1.begin(115200)）はスケッチ側で事前に行う必要があります。
   */
  void begin() {
    if (_deRePin >= 0) {
      pinMode(_deRePin, OUTPUT);
      digitalWrite(_deRePin, LOW);  // 初期状態を受信モード（LOW）に設定
    }
  }

  /**
   * @brief センサに対して非同期（ノンブロッキング）で距離測定要求を送信します。
   * この関数を呼んだ後は即座に制御が返るため、getDistanceProcess() をループ内でポーリングして結果を取得します。
   */
  void requestDistance() {
    _rxIndex = 0;
    _state = STATE_WAITING;
    _queryTime = millis();

    // 距離レジスタ（REG_DISTANCE）から1レジスタ分（2バイト）のデータを非同期で読み出す要求を送信
    sendModbusReadRequest(_slaveAddress, REG_DISTANCE, 1);
  }

  /**
   * @brief 非同期測定の進捗状況をポーリング（監視）し、受信した応答のパースと検証を行います。
   * @param distance 測定が成功した際に、読み取った距離データ（mm）を格納する参照変数
   * @return 現在の測定ステータス（STATE_SUCCESS、STATE_WAITING など）
   */
  State getDistanceProcess(uint16_t &distance) {
    if (_state != STATE_WAITING) {
      return _state;
    }

    // シリアルバッファにたまっているデータを全て内部受信バッファへコピー
    while (_serial.available() > 0) {
      uint8_t b = _serial.read();
      if (_lastRxLength < sizeof(_lastRxBuffer)) {
        _lastRxBuffer[_lastRxLength++] = b;
      }
      if (_rxIndex < sizeof(_rxBuffer)) {
        _rxBuffer[_rxIndex++] = b;
      } else {
        _state = STATE_IDLE;
        return STATE_ERROR_RESPONSE;
      }
    }

    // 受信バッファの先頭がスレーブアドレスおよび期待するファンクションコードと一致するように位置合わせ
    alignRxBuffer(static_cast<uint8_t>(REG_DISTANCE.readFC));

    // Modbus例外レスポンス（5バイト）のチェック
    uint8_t exceptionFC = static_cast<uint8_t>(REG_DISTANCE.readFC) | 0x80;
    if (_rxIndex >= 5 && _rxBuffer[0] == _slaveAddress && _rxBuffer[1] == exceptionFC) {
      uint16_t calcCrc = calculateCRC(_rxBuffer, 3);
      uint16_t recvCrc = _rxBuffer[3] | (_rxBuffer[4] << 8);
      if (calcCrc == recvCrc) {
        _state = STATE_IDLE;
        return STATE_ERROR_RESPONSE;
      }
    }

    // 正常な応答レスポンス（7バイト）のチェック
    if (_rxIndex >= 7 && _rxBuffer[0] == _slaveAddress && _rxBuffer[1] == static_cast<uint8_t>(REG_DISTANCE.readFC) && _rxBuffer[2] == 0x02) {
      uint16_t calcCrc = calculateCRC(_rxBuffer, 5);
      uint16_t recvCrc = _rxBuffer[5] | (_rxBuffer[6] << 8);
      if (calcCrc == recvCrc) {
        distance = (_rxBuffer[3] << 8) | _rxBuffer[4];
        _state = STATE_IDLE;
        return STATE_SUCCESS;
      } else {
        _state = STATE_IDLE;
        return STATE_ERROR_CRC;
      }
    }

    // タイムアウトチェック
    if (millis() - _queryTime > _timeoutMs) {
      _state = STATE_IDLE;
      return STATE_TIMEOUT;
    }

    return STATE_WAITING;
  }

  /**
   * @brief 同期（ブロッキング）処理でセンサから距離を読み出します。
   * @param timeoutMs 応答待ちの最大タイムアウト時間（ミリ秒）
   * @return 測定距離（mm: 0〜65534）、エラー/範囲外の場合は 65535 (0xFFFF)、通信タイムアウトや異常時は -1
   */
  int32_t readDistanceBlocking(uint32_t timeoutMs = 200) {
    uint32_t prevTimeout = _timeoutMs;
    _timeoutMs = timeoutMs;

    requestDistance();

    uint16_t distance = 0xFFFF;
    uint32_t startTime = millis();

    while (millis() - startTime < timeoutMs) {
      State st = getDistanceProcess(distance);
      if (st == STATE_SUCCESS) {
        _timeoutMs = prevTimeout;
        return distance;
      } else if (st != STATE_WAITING) {
        _timeoutMs = prevTimeout;
        return -1;
      }
      delay(1);
    }

    _timeoutMs = prevTimeout;
    return -1;  // タイムアウト
  }

  /**
   * @brief センサのModbusスレーブアドレスを変更します。
   * 書き換え成功時、オブジェクト内部に保持しているターゲットスレーブアドレス（_slaveAddress）もこの新しい値に自動的に更新（同期）されます。
   * @param newAddress 設定する新しいスレーブアドレス（1〜247）
   * @return スレーブアドレスの変更が受理された場合は true、通信失敗や範囲外指定時は false
   */
  bool setSlaveAddress(uint8_t newAddress) {
    if (newAddress < 1 || newAddress > 247) {
      return false;
    }

    // 現在のスレーブアドレス宛てに変更要求を送信
    sendModbusWriteRequest(_slaveAddress, REG_SLAVE_ADDRESS, newAddress);

    // 書込み完了応答（FC: 0x06）を待ち受けて検証
    uint8_t rxData[2];
    if (receiveModbusResponseRaw(_slaveAddress, static_cast<uint8_t>(REG_SLAVE_ADDRESS.writeFC), rxData, 2, 300)) {
      _slaveAddress = newAddress;
      return true;
    }
    return false;
  }

  /**
   * @brief センサのボーレート設定を変更します（BaudRate enum型での指定）。
   * 注意: 設定値は書き込み完了後に即座に適用・反映されます（電源の再投入は不要です）。
   * 複数接続（デイジーチェーン）時は、すべてのセンサの速度変更コマンドを送り終えた後、メインスケッチ側でマイコンのシリアル速度を切り替えて同期させてください。
   * @param baud 設定する新しいボーレート（BaudRate型）
   * @return ボーレート変更要求が受理された場合は true、通信失敗時は false
   */
  bool setBaudRate(BaudRate baud) {
    // 現在のスレーブアドレス宛てに変更要求を送信
    sendModbusWriteRequest(_slaveAddress, REG_BAUD_RATE, static_cast<uint16_t>(baud));

    // 書込み完了応答（FC: 0x06）を待ち受けて検証
    uint8_t rxData[2];
    if (receiveModbusResponseRaw(_slaveAddress, static_cast<uint8_t>(REG_BAUD_RATE.writeFC), rxData, 2, 300)) {
      _currentBaudRate = static_cast<uint32_t>(baud) * 100;
      delay(200);  // センサの内部保存および速度切り替え処理待ち
      return true;
    }
    return false;
  }

  /**
   * @brief センサのボーレート設定をbps数値（9600, 115200など）で指定して変更します。
   * 注意: 設定値の適用・反映には、書き込み完了後にセンサの「電源再投入（再起動）」が必要です。
   * @param newBaudRate 設定する新しいボーレート（bps単位。対応値: 9600, 19200, 115200, 230400, 256000, 460800）
   * @return ボーレート変更要求が受理された場合は true、非対応のボーレート指定時や通信失敗時は false
   */
  bool setBaudRate(uint32_t newBaudRate) {
    uint16_t val = newBaudRate / 100;
    switch (static_cast<BaudRate>(val)) {
      case BaudRate::BAUD_9600:
      case BaudRate::BAUD_19200:
      case BaudRate::BAUD_115200:
      case BaudRate::BAUD_230400:
      case BaudRate::BAUD_256000:
      case BaudRate::BAUD_460800:
        return setBaudRate(static_cast<BaudRate>(val));
      default:
        return false;  // 非対応のボーレート
    }
  }

  /**
   * @brief 【ブロードキャスト読み出し】1:1接続されたセンサの現在のスレーブアドレスを読み出します。
   * 注意: この機能はバス上にセンサが「1台のみ」接続されている場合のみ使用してください。複数台接続されているとデータが衝突します。
   * @return 読み出したスレーブアドレス（1〜247）、通信失敗時は -1
   */
  int16_t readSlaveAddressBroadcast() {
    // 宛先 0xFF (ブロードキャスト読み出し) でスレーブアドレスレジスタを要求
    sendModbusReadRequest(0xFF, REG_SLAVE_ADDRESS, 1);

    uint8_t data[2];
    // 応答パケットも先頭(アドレス部)が 0xFF で返ってきます
    if (receiveModbusResponseRaw(0xFF, static_cast<uint8_t>(REG_SLAVE_ADDRESS.readFC), data, 2, 300)) {
      uint16_t val = (data[0] << 8) | data[1];
      _slaveAddress = static_cast<uint8_t>(val);  // キャッシュ値を更新
      return _slaveAddress;
    }
    return -1;
  }

  /**
   * @brief センサから現在の設定ボーレート値を読み出します。
   * @return 読み出したボーレート値（bps単位。例: 115200）、通信失敗時は -1
   */
  int32_t readBaudRate() {
    sendModbusReadRequest(_slaveAddress, REG_BAUD_RATE, 1);

    uint8_t data[2];
    if (receiveModbusResponse(_slaveAddress, REG_BAUD_RATE, data, 2, 300)) {
      uint16_t val = (data[0] << 8) | data[1];
      return static_cast<int32_t>(val) * 100;
    }
    return -1;
  }

  /**
   * @brief センサからソフトウェアバージョンを読み出します。
   * @return 読み出したバージョン（例: 0x0301 で V3.1）、通信失敗時は -1
   */
  int32_t readSoftwareVersion() {
    sendModbusReadRequest(_slaveAddress, REG_SOFTWARE_VERSION, 1);

    uint8_t data[2];
    if (receiveModbusResponse(_slaveAddress, REG_SOFTWARE_VERSION, data, 2, 300)) {
      return (data[0] << 8) | data[1];
    }
    return -1;
  }

  /**
   * @brief センサからシリアル番号を読み出します。
   * @return 読み出したシリアル番号（4バイト）、通信失敗時は -1
   */
  int64_t readSerialNumber() {
    sendModbusReadRequest(_slaveAddress, REG_SERIAL_NUMBER, 2);

    uint8_t data[4];
    if (receiveModbusResponse(_slaveAddress, REG_SERIAL_NUMBER, data, 4, 300)) {
      return (static_cast<uint32_t>(data[0]) << 24) | (static_cast<uint32_t>(data[1]) << 16) | (static_cast<uint32_t>(data[2]) << 8) | data[3];
    }
    return -1;
  }

  /**
   * @brief センサからモジュール情報（ソフトウェアバージョンと4バイトシリアル番号）を読み出します。
   * @param version 読み出したソフトウェアバージョンを格納する参照変数（例: 0x0301 で V3.1）
   * @param serialNumber 読み出したシリアル番号を格納する参照変数
   * @return 読み出しに成功した場合は true、通信失敗時は false
   */
  bool readModuleInfo(uint16_t &version, uint32_t &serialNumber) {
    sendModbusReadRequest(_slaveAddress, REG_SOFTWARE_VERSION, 3);

    uint8_t data[6];
    if (receiveModbusResponse(_slaveAddress, REG_SOFTWARE_VERSION, data, 6, 300)) {
      version = (data[0] << 8) | data[1];
      serialNumber = (static_cast<uint32_t>(data[2]) << 24) | (static_cast<uint32_t>(data[3]) << 16) | (static_cast<uint32_t>(data[4]) << 8) | data[5];
      return true;
    }
    return false;
  }

  /**
   * @brief センサを工場出荷時設定（アドレス: 1、ボーレート: 115200）に強制リセットします。
   * @return リセット命令が受理された場合は true、通信失敗時は false
   */
  bool factoryReset() {
    sendModbusWriteRequest(_slaveAddress, REG_FACTORY_RESET, 0x0001);

    // 書込み完了応答（FC: 0x06）を待ち受けて検証
    uint8_t rxData[2];
    if (receiveModbusResponseRaw(_slaveAddress, static_cast<uint8_t>(REG_FACTORY_RESET.writeFC), rxData, 2, 500)) {
      delay(500);         // センサの物理的な初期化と再起動時間待ち
      _slaveAddress = 1;  // 初期化後はスレーブアドレスが 1 に更新されます
      return true;
    }
    return false;
  }

  /**
   * @brief 現在オブジェクトでキャッシュしているスレーブアドレスを取得します。
   * @return スレーブアドレス番号
   */
  uint8_t getSlaveAddress() const {
    return _slaveAddress;
  }

  uint32_t getCurrentBaudRate() const {
    return _currentBaudRate;
  }

  uint8_t getLastTxLength() const { return _lastTxLength; }
  const uint8_t* getLastTxBuffer() const { return _lastTxBuffer; }
  
  uint8_t getLastRxLength() const { return _lastRxLength; }
  const uint8_t* getLastRxBuffer() const { return _lastRxBuffer; }

private:
  Stream &_serial;
  int _deRePin;
  uint8_t _slaveAddress;

  State _state;
  uint32_t _queryTime;
  uint32_t _timeoutMs;

  uint8_t _rxBuffer[64];
  uint8_t _rxIndex;
  uint32_t _currentBaudRate;

  uint8_t _lastTxBuffer[64];
  uint8_t _lastTxLength;
  uint8_t _lastRxBuffer[64];
  uint8_t _lastRxLength;

  // --- 共通I/Oヘルパーメソッド ---

  /**
   * @brief センサへModbus読み出しリクエスト（FC 0x03 または 0x04）を送信します。
   * @param slaveAddr 送信先のスレーブアドレス
   * @param reg レジスタの定義（RegDef）
   * @param registerCount 要求するレジスタ数量
   */
  void sendModbusReadRequest(uint8_t slaveAddr, const RegDef &reg, uint16_t registerCount) {
    if (reg.readFC == Function::NONE) return;
    sendModbusFrame(slaveAddr, static_cast<uint8_t>(reg.readFC), reg.address, registerCount);
  }

  /**
   * @brief センサへModbus単一書き込みリクエスト（FC 0x06）を送信します。
   * @param slaveAddr 送信先のスレーブアドレス
   * @param reg レジスタの定義（RegDef）
   * @param value 書き込む設定値
   */
  void sendModbusWriteRequest(uint8_t slaveAddr, const RegDef &reg, uint16_t value) {
    if (reg.writeFC == Function::NONE) return;
    sendModbusFrame(slaveAddr, static_cast<uint8_t>(reg.writeFC), reg.address, value);
  }

  /**
   * @brief センサからのModbus応答フレームを受信し、期待したレジスタ定義に合致するかパース・検証します。
   */
  bool receiveModbusResponse(uint8_t slaveAddr, const RegDef &reg, uint8_t *dataDest, uint8_t expectedDataBytes, uint32_t timeoutMs) {
    Function fc = reg.readFC;  // 現在、受信検証を伴う同期呼び出しは読み出しのみ
    if (fc == Function::NONE) return false;
    return receiveModbusResponseRaw(slaveAddr, static_cast<uint8_t>(fc), dataDest, expectedDataBytes, timeoutMs);
  }

  /**
   * @brief 送信制御（DE/RE）ピンの制御を伴って、生のModbus 8バイトリクエストフレームを送信します。
   */
  void sendModbusFrame(uint8_t slaveAddr, uint8_t functionCode, uint16_t startAddress, uint16_t valueOrCount) {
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
    memcpy(_lastTxBuffer, frame, 8);
    _lastRxLength = 0;

    // 送信前に受信シリアルバッファの残骸を一度クリアする
    while (_serial.available() > 0) {
      _serial.read();
    }

    if (_deRePin >= 0) {
      digitalWrite(_deRePin, HIGH);  // 送信モードに設定
    }

    _serial.write(frame, 8);
    _serial.flush();  // 送信完了を待つ

    // 送信完了直後に、半二重回線で跳ね返ってきたエコーバック（8バイト）をすべて読み捨ててクリアする
    delayMicroseconds(50);
    while (_serial.available() > 0) {
      _serial.read();
    }

    if (_deRePin >= 0) {
      digitalWrite(_deRePin, LOW);  // 受信モードに戻す
    }
  }

  /**
   * @brief 生のシリアル通信バッファを監視し、期待する応答をブロッキングで受信・アライメント・CRC検証します。
   */
  bool receiveModbusResponseRaw(uint8_t slaveAddr, uint8_t expectedFunc, uint8_t *dataDest, uint8_t expectedDataBytes, uint32_t timeoutMs) {
    uint32_t startTime = millis();
    uint8_t rxIdx = 0;
    uint8_t expectedSize = (expectedFunc == 0x06) ? 8 : (expectedDataBytes + 5);
    uint8_t rxBuf[32];

    while (millis() - startTime < timeoutMs) {
      while (_serial.available() > 0 && rxIdx < sizeof(rxBuf)) {
        uint8_t b = _serial.read();
        rxBuf[rxIdx++] = b;
        if (_lastRxLength < sizeof(_lastRxBuffer)) {
          _lastRxBuffer[_lastRxLength++] = b;
        }
      }

      // 受信開始位置をスレーブアドレスとファンクションコードで位置合わせ（アライメント）
      while (rxIdx > 0) {
        if (rxBuf[0] == slaveAddr) {
          if (rxIdx >= 2) {
            uint8_t exceptionFunc = expectedFunc | 0x80;
            if (rxBuf[1] == expectedFunc || rxBuf[1] == exceptionFunc) {
              break;
            } else {
              for (uint8_t i = 1; i < rxIdx; i++) rxBuf[i - 1] = rxBuf[i];
              rxIdx--;
              continue;
            }
          } else {
            break;
          }
        } else {
          for (uint8_t i = 1; i < rxIdx; i++) rxBuf[i - 1] = rxBuf[i];
          rxIdx--;
        }
      }

      // エラーレスポンス（例外応答）受信時のCRC検証と判定
      if (rxIdx >= 5 && rxBuf[1] == (expectedFunc | 0x80)) {
        uint16_t calcCrc = calculateCRC(rxBuf, 3);
        uint16_t recvCrc = rxBuf[3] | (rxBuf[4] << 8);
        if (calcCrc == recvCrc) {
          return false;  // 例外応答を検出
        }
      }

      // 正常なデータフレーム受信時のCRC検証とパース
      if (rxIdx >= expectedSize) {
        uint16_t calcCrc = calculateCRC(rxBuf, expectedSize - 2);
        uint16_t recvCrc = rxBuf[expectedSize - 2] | (rxBuf[expectedSize - 1] << 8);
        if (calcCrc == recvCrc) {
          if (expectedFunc != 0x06 && rxBuf[2] == expectedDataBytes) {
            memcpy(dataDest, &rxBuf[3], expectedDataBytes);
            return true;
          } else if (expectedFunc == 0x06) {
            memcpy(dataDest, &rxBuf[4], 2);
            return true;
          }
        }
        return false;  // CRC破損または長さ不整合
      }
      delay(1);
    }
    return false;  // タイムアウト
  }

  // CRC-16 Modbus 計算エンジン
  uint16_t calculateCRC(const uint8_t *data, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
      crc ^= data[i];
      for (int j = 0; j < 8; j++) {
        if (crc & 0x0001) {
          crc = (crc >> 1) ^ 0xA001;
        } else {
          crc >>= 1;
        }
      }
    }
    return crc;
  }

  // 受信バッファのアライメント処理
  void alignRxBuffer(uint8_t functionCode) {
    uint8_t exceptionCode = functionCode | 0x80;
    while (_rxIndex > 0) {
      if (_rxBuffer[0] == _slaveAddress) {
        if (_rxIndex >= 2) {
          if (_rxBuffer[1] == functionCode || _rxBuffer[1] == exceptionCode) {
            break;
          } else {
            shiftRxBuffer();
            continue;
          }
        } else {
          break;
        }
      } else {
        shiftRxBuffer();
      }
    }
  }

  // バッファのスライド処理
  void shiftRxBuffer() {
    if (_rxIndex > 0) {
      for (uint8_t i = 1; i < _rxIndex; i++) {
        _rxBuffer[i - 1] = _rxBuffer[i];
      }
      _rxIndex--;
    }
  }
};

#endif  // SDF04D_H
