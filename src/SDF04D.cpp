#include "SDF04D.h"

SDF04D::SDF04D(HardwareSerial &serial, int deRePin, uint8_t slaveAddress)
  : _serial(serial), _deRePin(deRePin), _slaveAddress(slaveAddress), _state(STATE_IDLE), _queryTime(0), _timeoutMs(200), _rxIndex(0) {
}

void SDF04D::begin() {
  if (_deRePin >= 0) {
    pinMode(_deRePin, OUTPUT);
    digitalWrite(_deRePin, LOW);  // Set to receive mode initially
  }
}

void SDF04D::requestDistance() {
  // Clear serial RX buffer
  while (_serial.available() > 0) {
    _serial.read();
  }

  _rxIndex = 0;
  _state = STATE_WAITING;
  _queryTime = millis();

  uint8_t frame[8];
  frame[0] = _slaveAddress;
  frame[1] = 0x04;  // Read Input Registers
  frame[2] = 0x00;  // Register Address High
  frame[3] = 0x00;  // Register Address Low
  frame[4] = 0x00;  // Quantity High
  frame[5] = 0x01;  // Quantity Low (1 register = 2 bytes)

  uint16_t crc = calculateCRC(frame, 6);
  frame[6] = crc & 0xFF;         // Low byte
  frame[7] = (crc >> 8) & 0xFF;  // High byte

  // Enable transmit mode
  if (_deRePin >= 0) {
    digitalWrite(_deRePin, HIGH);
  }

  _serial.write(frame, 8);
  _serial.flush();  // Wait until all bytes are transmitted

  // Revert to receive mode
  if (_deRePin >= 0) {
    digitalWrite(_deRePin, LOW);
  }
}

SDF04D::State SDF04D::getDistanceProcess(uint16_t &distance) {
  if (_state != STATE_WAITING) {
    return _state;
  }

  // Read available bytes
  while (_serial.available() > 0) {
    if (_rxIndex < sizeof(_rxBuffer)) {
      _rxBuffer[_rxIndex++] = _serial.read();
    } else {
      // Buffer overflow, reset and set error
      _state = STATE_IDLE;
      return STATE_ERROR_RESPONSE;
    }
  }

  // Align buffer to the expected slave address and function code
  alignRxBuffer(0x04);

  // Check for Modbus exception response (5 bytes)
  // [Addr] [0x84] [ExceptionCode] [CrcL] [CrcH]
  if (_rxIndex >= 5 && _rxBuffer[0] == _slaveAddress && _rxBuffer[1] == 0x84) {
    uint16_t calcCrc = calculateCRC(_rxBuffer, 3);
    uint16_t recvCrc = _rxBuffer[3] | (_rxBuffer[4] << 8);
    if (calcCrc == recvCrc) {
      _state = STATE_IDLE;
      return STATE_ERROR_RESPONSE;
    }
  }

  // Check for normal response (7 bytes)
  // [Addr] [0x04] [ByteCount: 0x02] [DataHigh] [DataLow] [CrcL] [CrcH]
  if (_rxIndex >= 7 && _rxBuffer[0] == _slaveAddress && _rxBuffer[1] == 0x04 && _rxBuffer[2] == 0x02) {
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

  // Check for timeout
  if (millis() - _queryTime > _timeoutMs) {
    _state = STATE_IDLE;
    return STATE_TIMEOUT;
  }

  return STATE_WAITING;
}

int32_t SDF04D::readDistanceBlocking(uint32_t timeoutMs) {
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
  return -1;  // Timeout
}

bool SDF04D::setSlaveAddress(uint8_t newAddress) {
  if (newAddress < 1 || newAddress > 247) {
    return false;
  }

  // We write to Register 0x0002 (Slave Address) using Broadcast Address 0x00
  // because V3.1 firmware ignores direct unicast writes to 0x0002.
  uint8_t frame[8];
  frame[0] = 0x00;  // Broadcast
  frame[1] = 0x06;  // Write Single Register
  frame[2] = 0x00;
  frame[3] = 0x02;  // Register 0x0002 (Slave Address on V3.1)
  frame[4] = 0x00;
  frame[5] = newAddress;

  uint16_t crc = calculateCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  // Clear RX buffer
  while (_serial.available() > 0) {
    _serial.read();
  }

  // Send request
  if (_deRePin >= 0)
    digitalWrite(_deRePin, HIGH);
  _serial.write(frame, 8);
  _serial.flush();
  if (_deRePin >= 0)
    digitalWrite(_deRePin, LOW);

  // Give the sensor time to write to EEPROM
  delay(200);
  _slaveAddress = newAddress;
  return true;
}

bool SDF04D::setBaudRate(uint32_t newBaudRate) {
  uint16_t val = 0;
  if (newBaudRate == 9600)
    val = 96;
  else if (newBaudRate == 19200)
    val = 192;
  else if (newBaudRate == 115200)
    val = 1152;
  else if (newBaudRate == 230400)
    val = 2304;
  else if (newBaudRate == 256000)
    val = 2560;
  else if (newBaudRate == 460800)
    val = 4608;
  else
    return false;  // Unsupported baud rate

  // We write to Register 0x0001 (Baud Rate) using Broadcast Address 0x00
  // because V3.1 firmware ignores direct unicast writes to 0x0001.
  uint8_t frame[8];
  frame[0] = 0x00;  // Broadcast
  frame[1] = 0x06;  // Write Single Register
  frame[2] = 0x00;
  frame[3] = 0x01;  // Register 0x0001 (Baud Rate on V3.1)
  frame[4] = (val >> 8) & 0xFF;
  frame[5] = val & 0xFF;

  uint16_t crc = calculateCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  while (_serial.available() > 0) {
    _serial.read();
  }

  if (_deRePin >= 0)
    digitalWrite(_deRePin, HIGH);
  _serial.write(frame, 8);
  _serial.flush();
  if (_deRePin >= 0)
    digitalWrite(_deRePin, LOW);

  // Give the sensor time to save settings and reboot UART
  delay(200);
  return true;
}

int32_t SDF04D::readBaudRate() {
  uint8_t frame[8];
  frame[0] = _slaveAddress;
  frame[1] = 0x03;  // Read Holding Registers
  frame[2] = 0x00;
  frame[3] = 0x01;  // Register 0x0001 (Baud Rate on V3.1)
  frame[4] = 0x00;
  frame[5] = 0x01;  // 1 register

  uint16_t crc = calculateCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  while (_serial.available() > 0) {
    _serial.read();
  }

  if (_deRePin >= 0)
    digitalWrite(_deRePin, HIGH);
  _serial.write(frame, 8);
  _serial.flush();
  if (_deRePin >= 0)
    digitalWrite(_deRePin, LOW);

  uint32_t startTime = millis();
  uint8_t rxIdx = 0;
  uint8_t rxBuf[16];

  while (millis() - startTime < 300) {
    while (_serial.available() > 0 && rxIdx < sizeof(rxBuf)) {
      rxBuf[rxIdx++] = _serial.read();
    }

    while (rxIdx > 0) {
      if (rxBuf[0] == _slaveAddress) {
        if (rxIdx >= 2) {
          if (rxBuf[1] == 0x03 || rxBuf[1] == 0x83) {
            break;
          } else {
            for (uint8_t i = 1; i < rxIdx; i++)
              rxBuf[i - 1] = rxBuf[i];
            rxIdx--;
            continue;
          }
        } else {
          break;
        }
      } else {
        for (uint8_t i = 1; i < rxIdx; i++)
          rxBuf[i - 1] = rxBuf[i];
        rxIdx--;
      }
    }

    if (rxIdx >= 5 && rxBuf[1] == 0x83) {
      uint16_t calcCrc = calculateCRC(rxBuf, 3);
      uint16_t recvCrc = rxBuf[3] | (rxBuf[4] << 8);
      if (calcCrc == recvCrc)
        return -1;
    }

    if (rxIdx >= 7 && rxBuf[1] == 0x03 && rxBuf[2] == 0x02) {
      uint16_t calcCrc = calculateCRC(rxBuf, 5);
      uint16_t recvCrc = rxBuf[5] | (rxBuf[6] << 8);
      if (calcCrc == recvCrc) {
        uint16_t val = (rxBuf[3] << 8) | rxBuf[4];
        return (int32_t)val * 100;
      } else {
        return -1;
      }
    }
    delay(1);
  }
  return -1;
}

bool SDF04D::readModuleInfo(uint16_t &version, uint32_t &serialNumber) {
  uint8_t frame[8];
  frame[0] = _slaveAddress;
  frame[1] = 0x03;  // Read Holding Registers
  frame[2] = 0x00;
  frame[3] = 0x04;  // Start register address 0x0004
  frame[4] = 0x00;
  frame[5] = 0x03;  // Read 3 registers (0x0004, 0x0005, 0x0006)

  uint16_t crc = calculateCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  while (_serial.available() > 0) {
    _serial.read();
  }

  if (_deRePin >= 0)
    digitalWrite(_deRePin, HIGH);
  _serial.write(frame, 8);
  _serial.flush();
  if (_deRePin >= 0)
    digitalWrite(_deRePin, LOW);

  uint32_t startTime = millis();
  uint8_t rxIdx = 0;
  uint8_t rxBuf[24];

  while (millis() - startTime < 300) {
    while (_serial.available() > 0 && rxIdx < sizeof(rxBuf)) {
      rxBuf[rxIdx++] = _serial.read();
    }

    while (rxIdx > 0) {
      if (rxBuf[0] == _slaveAddress) {
        if (rxIdx >= 2) {
          if (rxBuf[1] == 0x03 || rxBuf[1] == 0x83) {
            break;
          } else {
            for (uint8_t i = 1; i < rxIdx; i++)
              rxBuf[i - 1] = rxBuf[i];
            rxIdx--;
            continue;
          }
        } else {
          break;
        }
      } else {
        for (uint8_t i = 1; i < rxIdx; i++)
          rxBuf[i - 1] = rxBuf[i];
        rxIdx--;
      }
    }

    if (rxIdx >= 5 && rxBuf[1] == 0x83) {
      uint16_t calcCrc = calculateCRC(rxBuf, 3);
      uint16_t recvCrc = rxBuf[3] | (rxBuf[4] << 8);
      if (calcCrc == recvCrc)
        return false;
    }

    // Expected response size: 1 + 1 + 1 + 6 + 2 = 11 bytes
    // [Addr] [0x03] [ByteCount: 0x06] [Data...] [CrcL] [CrcH]
    if (rxIdx >= 11 && rxBuf[1] == 0x03 && rxBuf[2] == 0x06) {
      uint16_t calcCrc = calculateCRC(rxBuf, 9);
      uint16_t recvCrc = rxBuf[9] | (rxBuf[10] << 8);
      if (calcCrc == recvCrc) {
        version = (rxBuf[3] << 8) | rxBuf[4];
        serialNumber = ((uint32_t)rxBuf[5] << 24) | ((uint32_t)rxBuf[6] << 16) | ((uint32_t)rxBuf[7] << 8) | (rxBuf[8]);
        return true;
      } else {
        return false;
      }
    }
    delay(1);
  }
  return false;
}

bool SDF04D::factoryReset() {
  uint8_t frame[8];
  frame[0] = 0x00;  // Use broadcast address 0x00 for factory reset
  frame[1] = 0x06;  // Write Single Register
  frame[2] = 0x00;
  frame[3] = 0x0F;  // Register 0x000F (Factory Reset Register)
  frame[4] = 0x00;
  frame[5] = 0x01;  // Value 0x0001

  uint16_t crc = calculateCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  while (_serial.available() > 0) {
    _serial.read();
  }

  if (_deRePin >= 0)
    digitalWrite(_deRePin, HIGH);
  _serial.write(frame, 8);
  _serial.flush();
  if (_deRePin >= 0)
    digitalWrite(_deRePin, LOW);

  delay(500);         // Wait for physical factory reset and reboot
  _slaveAddress = 1;  // Device reset updates its address to 1
  return true;
}

void SDF04D::alignRxBuffer(uint8_t functionCode) {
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

void SDF04D::shiftRxBuffer() {
  if (_rxIndex > 0) {
    for (uint8_t i = 1; i < _rxIndex; i++) {
      _rxBuffer[i - 1] = _rxBuffer[i];
    }
    _rxIndex--;
  }
}

uint16_t SDF04D::calculateCRC(const uint8_t *data, uint16_t length) {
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
