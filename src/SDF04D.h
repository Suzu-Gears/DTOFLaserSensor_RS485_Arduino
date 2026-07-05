#ifndef SDF04D_H
#define SDF04D_H

#include <Arduino.h>

class SDF04D {
public:
  enum State {
    STATE_IDLE,
    STATE_WAITING,
    STATE_SUCCESS,
    STATE_TIMEOUT,
    STATE_ERROR_CRC,
    STATE_ERROR_RESPONSE
  };

  enum class BaudRate : uint16_t {
    BAUD_9600 = 96,
    BAUD_19200 = 192,
    BAUD_115200 = 1152,
    BAUD_230400 = 2304,
    BAUD_256000 = 2560,
    BAUD_460800 = 4608
  };

  enum class Function : uint8_t {
    NONE = 0x00,
    READ_HOLDING = 0x03,
    READ_INPUT = 0x04,
    WRITE_SINGLE = 0x06
  };

  struct RegDef {
    uint16_t address;
    Function readFC;
    Function writeFC;
  };

  static constexpr RegDef REG_DISTANCE = { 0x0000, Function::READ_INPUT, Function::NONE };
  static constexpr RegDef REG_BAUD_RATE = { 0x0001, Function::READ_HOLDING, Function::WRITE_SINGLE };
  static constexpr RegDef REG_SLAVE_ADDRESS = { 0x0002, Function::READ_HOLDING, Function::WRITE_SINGLE };
  static constexpr RegDef REG_SOFTWARE_VERSION = { 0x0004, Function::READ_HOLDING, Function::NONE };
  static constexpr RegDef REG_SERIAL_NUMBER = { 0x0005, Function::READ_HOLDING, Function::NONE };
  static constexpr RegDef REG_FACTORY_RESET = { 0x000F, Function::NONE, Function::WRITE_SINGLE };

  SDF04D(Stream &serial, uint8_t slaveAddress = 0x01, int deRePin = -1)
    : _serial(serial), _deRePin(deRePin), _slaveAddress(slaveAddress),
      _state(STATE_IDLE), _queryTime(0), _timeoutMs(200), _rxIndex(0), _currentBaudRate(115200) {}

  void begin() {
    if (_deRePin >= 0) {
      pinMode(_deRePin, OUTPUT);
      digitalWrite(_deRePin, LOW);
    }
  }

  void requestDistance() {
    _rxIndex = 0;
    _state = STATE_WAITING;
    _queryTime = millis();
    sendModbusReadRequest(_slaveAddress, REG_DISTANCE, 1);
  }

  State getDistanceProcess(uint16_t &distance) {
    if (_state != STATE_WAITING) {
      return _state;
    }

    while (_serial.available() > 0) {
      if (_rxIndex < sizeof(_rxBuffer)) {
        _rxBuffer[_rxIndex++] = _serial.read();
      } else {
        _state = STATE_IDLE;
        return STATE_ERROR_RESPONSE;
      }
    }

    alignRxBuffer(static_cast<uint8_t>(REG_DISTANCE.readFC));

    uint8_t exceptionFC = static_cast<uint8_t>(REG_DISTANCE.readFC) | EXCEPTION_FLAG;
    if (_rxIndex >= 5 && _rxBuffer[0] == _slaveAddress && _rxBuffer[1] == exceptionFC) {
      uint16_t calcCrc = calculateCRC(_rxBuffer, 3);
      uint16_t recvCrc = _rxBuffer[3] | (_rxBuffer[4] << 8);
      if (calcCrc == recvCrc) {
        _state = STATE_IDLE;
        return STATE_ERROR_RESPONSE;
      }
    }

    if (_rxIndex >= 7 && _rxBuffer[0] == _slaveAddress && _rxBuffer[1] == static_cast<uint8_t>(REG_DISTANCE.readFC) && _rxBuffer[2] == 0x02) {
      uint16_t calcCrc = calculateCRC(_rxBuffer, 5);
      uint16_t recvCrc = _rxBuffer[5] | (_rxBuffer[6] << 8);
      if (calcCrc == recvCrc) {
        distance = bytesToUint16(&_rxBuffer[3]);
        _state = STATE_IDLE;
        return STATE_SUCCESS;
      } else {
        _state = STATE_IDLE;
        return STATE_ERROR_CRC;
      }
    }

    if (millis() - _queryTime > _timeoutMs) {
      _state = STATE_IDLE;
      return STATE_TIMEOUT;
    }

    return STATE_WAITING;
  }

  int32_t readDistanceBlocking(uint32_t timeoutMs = 200, bool useDelay = true) {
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
      if (useDelay) {
        delay(1);
      } else {
        yield();
      }
    }

    _timeoutMs = prevTimeout;
    return -1;
  }

  bool setSlaveAddress(uint8_t newAddress) {
    if (newAddress < 1 || newAddress > 247) {
      return false;
    }

    sendModbusWriteRequest(_slaveAddress, REG_SLAVE_ADDRESS, newAddress);

    uint8_t rxData[2];
    if (receiveModbusResponseRaw(_slaveAddress, static_cast<uint8_t>(REG_SLAVE_ADDRESS.writeFC), rxData, 2, 300)) {
      _slaveAddress = newAddress;
      return true;
    }
    return false;
  }

  bool setBaudRate(BaudRate baud) {
    sendModbusWriteRequest(_slaveAddress, REG_BAUD_RATE, static_cast<uint16_t>(baud));

    uint8_t rxData[2];
    if (receiveModbusResponseRaw(_slaveAddress, static_cast<uint8_t>(REG_BAUD_RATE.writeFC), rxData, 2, 300)) {
      _currentBaudRate = static_cast<uint32_t>(baud) * 100;
      delay(200);
      return true;
    }
    return false;
  }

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
        return false;
    }
  }

  int16_t readSlaveAddressBroadcast() {
    sendModbusReadRequest(BROADCAST_ADDR, REG_SLAVE_ADDRESS, 1);

    uint8_t data[2];
    if (receiveModbusResponseRaw(BROADCAST_ADDR, static_cast<uint8_t>(REG_SLAVE_ADDRESS.readFC), data, 2, 300)) {
      uint16_t val = bytesToUint16(data);
      _slaveAddress = static_cast<uint8_t>(val);
      return _slaveAddress;
    }
    return -1;
  }

  int32_t readBaudRate() {
    sendModbusReadRequest(_slaveAddress, REG_BAUD_RATE, 1);

    uint8_t data[2];
    if (receiveModbusResponse(_slaveAddress, REG_BAUD_RATE, data, 2, 300)) {
      uint16_t val = bytesToUint16(data);
      return static_cast<int32_t>(val) * 100;
    }
    return -1;
  }

  int32_t readSoftwareVersion() {
    sendModbusReadRequest(_slaveAddress, REG_SOFTWARE_VERSION, 1);

    uint8_t data[2];
    if (receiveModbusResponse(_slaveAddress, REG_SOFTWARE_VERSION, data, 2, 300)) {
      return bytesToUint16(data);
    }
    return -1;
  }

  int64_t readSerialNumber() {
    sendModbusReadRequest(_slaveAddress, REG_SERIAL_NUMBER, 2);

    uint8_t data[4];
    if (receiveModbusResponse(_slaveAddress, REG_SERIAL_NUMBER, data, 4, 300)) {
      return bytesToUint32(data);
    }
    return -1;
  }

  bool readModuleInfo(uint16_t &version, uint32_t &serialNumber) {
    sendModbusReadRequest(_slaveAddress, REG_SOFTWARE_VERSION, 3);

    uint8_t data[6];
    if (receiveModbusResponse(_slaveAddress, REG_SOFTWARE_VERSION, data, 6, 300)) {
      version = bytesToUint16(&data[0]);
      serialNumber = bytesToUint32(&data[2]);
      return true;
    }
    return false;
  }

  bool factoryReset() {
    sendModbusWriteRequest(_slaveAddress, REG_FACTORY_RESET, 0x0001);

    uint8_t rxData[2];
    if (receiveModbusResponseRaw(_slaveAddress, static_cast<uint8_t>(REG_FACTORY_RESET.writeFC), rxData, 2, 500)) {
      delay(500);
      _slaveAddress = 1;
      return true;
    }
    return false;
  }

  uint8_t getSlaveAddress() const {
    return _slaveAddress;
  }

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

  static constexpr uint8_t MODBUS_FRAME_SIZE = 8;
  static constexpr uint8_t EXCEPTION_FLAG = 0x80;
  static constexpr uint8_t BROADCAST_ADDR = 0xFF;

  uint16_t bytesToUint16(const uint8_t *data) const {
    return (static_cast<uint16_t>(data[0]) << 8) | data[1];
  }

  uint32_t bytesToUint32(const uint8_t *data) const {
    return (static_cast<uint32_t>(data[0]) << 24) | (static_cast<uint32_t>(data[1]) << 16) | (static_cast<uint32_t>(data[2]) << 8) | data[3];
  }

  void sendModbusReadRequest(uint8_t slaveAddr, const RegDef &reg, uint16_t registerCount) {
    if (reg.readFC == Function::NONE) return;
    sendModbusFrame(slaveAddr, static_cast<uint8_t>(reg.readFC), reg.address, registerCount);
  }

  void sendModbusWriteRequest(uint8_t slaveAddr, const RegDef &reg, uint16_t value) {
    if (reg.writeFC == Function::NONE) return;
    sendModbusFrame(slaveAddr, static_cast<uint8_t>(reg.writeFC), reg.address, value);
  }

  bool receiveModbusResponse(uint8_t slaveAddr, const RegDef &reg, uint8_t *dataDest, uint8_t expectedDataBytes, uint32_t timeoutMs) {
    Function fc = reg.readFC;
    if (fc == Function::NONE) return false;
    return receiveModbusResponseRaw(slaveAddr, static_cast<uint8_t>(fc), dataDest, expectedDataBytes, timeoutMs);
  }

  void sendModbusFrame(uint8_t slaveAddr, uint8_t functionCode, uint16_t startAddress, uint16_t valueOrCount) {
    uint8_t frame[MODBUS_FRAME_SIZE];
    frame[0] = slaveAddr;
    frame[1] = functionCode;
    frame[2] = (startAddress >> 8) & 0xFF;
    frame[3] = startAddress & 0xFF;
    frame[4] = (valueOrCount >> 8) & 0xFF;
    frame[5] = valueOrCount & 0xFF;

    uint16_t crc = calculateCRC(frame, 6);
    frame[6] = crc & 0xFF;
    frame[7] = (crc >> 8) & 0xFF;

    while (_serial.available() > 0) {
      _serial.read();
    }

    if (_deRePin >= 0) {
      digitalWrite(_deRePin, HIGH);
    }

    _serial.write(frame, MODBUS_FRAME_SIZE);
    _serial.flush();

    // エコーバック待機時間は元通り短く戻す。
    // Arduinoのflush()はTXが空になるまで待つため、直後にLOWに戻して問題ない。
    // もしトランシーバ依存で数us必要なら50usが安全。
    delayMicroseconds(50);

    // エコーバック除去も元々のシンプルな形に戻す
    while (_serial.available() > 0) {
      _serial.read();
    }

    if (_deRePin >= 0) {
      digitalWrite(_deRePin, LOW);
    }
  }

  bool receiveModbusResponseRaw(uint8_t slaveAddr, uint8_t expectedFunc, uint8_t *dataDest, uint8_t expectedDataBytes, uint32_t timeoutMs) {
    uint32_t startTime = millis();
    uint8_t rxIdx = 0;
    uint8_t expectedSize = (expectedFunc == 0x06) ? 8 : (expectedDataBytes + 5);
    uint8_t rxBuf[32];

    while (millis() - startTime < timeoutMs) {
      while (_serial.available() > 0 && rxIdx < sizeof(rxBuf)) {
        rxBuf[rxIdx++] = _serial.read();
      }

      uint8_t exceptionFunc = expectedFunc | EXCEPTION_FLAG;
      uint8_t skipCount = 0;

      while (skipCount < rxIdx) {
        if (rxBuf[skipCount] == slaveAddr) {
          if ((rxIdx - skipCount) >= 2) {
            if (rxBuf[skipCount + 1] == expectedFunc || rxBuf[skipCount + 1] == exceptionFunc) {
              break;
            }
          } else {
            break;
          }
        }
        skipCount++;
      }

      if (skipCount > 0) {
        if (skipCount >= rxIdx) {
          rxIdx = 0;
        } else {
          memmove(rxBuf, rxBuf + skipCount, rxIdx - skipCount);
          rxIdx -= skipCount;
        }
      }

      if (rxIdx >= 5 && rxBuf[1] == exceptionFunc) {
        uint16_t calcCrc = calculateCRC(rxBuf, 3);
        uint16_t recvCrc = rxBuf[3] | (rxBuf[4] << 8);
        if (calcCrc == recvCrc) {
          return false;
        }
      }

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
        return false;
      }
      delay(1);
    }
    return false;
  }

  uint16_t calculateCRC(const uint8_t *data, uint16_t length) const {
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

  void alignRxBuffer(uint8_t functionCode) {
    uint8_t exceptionCode = functionCode | EXCEPTION_FLAG;
    uint8_t skipCount = 0;

    while (skipCount < _rxIndex) {
      if (_rxBuffer[skipCount] == _slaveAddress) {
        if ((_rxIndex - skipCount) >= 2) {
          uint8_t fc = _rxBuffer[skipCount + 1];
          if (fc == functionCode || fc == exceptionCode) {
            break;
          }
        } else {
          break;
        }
      }
      skipCount++;
    }

    if (skipCount > 0) {
      shiftRxBuffer(skipCount);
    }
  }

  void shiftRxBuffer(uint8_t count = 1) {
    if (count == 0) return;
    if (count >= _rxIndex) {
      _rxIndex = 0;
    } else {
      memmove(_rxBuffer, _rxBuffer + count, _rxIndex - count);
      _rxIndex -= count;
    }
  }
};

#endif  // SDF04D_H
