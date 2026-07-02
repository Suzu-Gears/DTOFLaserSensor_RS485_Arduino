#ifndef SDF04D_H
#define SDF04D_H

#include <Arduino.h>

class SDF04D {
public:
  // Process states for non-blocking distance measurement
  enum State {
    STATE_IDLE,
    STATE_WAITING,
    STATE_SUCCESS,
    STATE_TIMEOUT,
    STATE_ERROR_CRC,
    STATE_ERROR_RESPONSE
  };

  /**
     * @brief Constructor
     * @param serial HardwareSerial reference to use (e.g. Serial1 on Pico)
     * @param deRePin GPIO pin used for RS485 DE/RE control. Pass -1 if using auto-flow control
     * @param slaveAddress Modbus slave address of the sensor (default: 0x01, broadcast: 0x00)
     */
  SDF04D(HardwareSerial &serial, int deRePin = -1, uint8_t slaveAddress = 0x01);

  /**
     * @brief Initialize the library. Configures DE/RE pin if set.
     * Note: You must initialize the Serial port (e.g. Serial1.begin(115200)) separately.
     */
  void begin();

  /**
     * @brief Asynchronously requests a distance measurement from the sensor (non-blocking).
     * Call getDistanceProcess() to poll the status and retrieve the result.
     */
  void requestDistance();

  /**
     * @brief Polls the status of the non-blocking distance measurement.
     * @param distance Reference where the read distance (in mm) will be stored on success.
     * @return Current state of the process (STATE_SUCCESS, STATE_WAITING, etc.)
     */
  State getDistanceProcess(uint16_t &distance);

  /**
     * @brief Reads distance from the sensor in a blocking manner.
     * @param timeoutMs Timeout duration in milliseconds
     * @return Distance in mm (0 to 65534), or 65535 (0xFFFF) for sensor out of range/error,
     *         or -1 for serial communication/timeout/CRC error.
     */
  int32_t readDistanceBlocking(uint32_t timeoutMs = 200);

  /**
     * @brief Changes the Modbus slave address of the sensor.
     * @param newAddress The new address (1 to 247)
     * @return true if successful, false otherwise
     */
  bool setSlaveAddress(uint8_t newAddress);

  /**
     * @brief Sets the baud rate of the sensor.
     * Supported baud rates: 9600, 19200, 115200, 230400, 256000, 460800
     * @param newBaudRate The new baud rate
     * @return true if successful, false otherwise
     */
  bool setBaudRate(uint32_t newBaudRate);

  /**
     * @brief Reads the current baud rate of the sensor.
     * @return Baud rate (bps), or -1 if communication failed
     */
  int32_t readBaudRate();

  /**
     * @brief Reads module information (Software Version and Serial Number) from holding registers.
     * @param version Reference to store the software version (e.g., 0x0100 for V1.0)
     * @param serialNumber Reference to store the 4-byte serial number
     * @return true if successful, false otherwise
     */
  bool readModuleInfo(uint16_t &version, uint32_t &serialNumber);

  /**
     * @brief Performs a factory reset on the sensor.
     * Resets slave address to 1 and baud rate to 115200.
     * @return true if successful, false otherwise
     */
  bool factoryReset();

  /**
     * @brief Helper to get the current slave address stored in the library object.
     * @return Current slave address
     */
  uint8_t getSlaveAddress() const {
    return _slaveAddress;
  }

private:
  HardwareSerial &_serial;
  int _deRePin;
  uint8_t _slaveAddress;

  State _state;
  uint32_t _queryTime;
  uint32_t _timeoutMs;

  uint8_t _rxBuffer[64];
  uint8_t _rxIndex;

  uint16_t calculateCRC(const uint8_t *data, uint16_t length);
  void alignRxBuffer(uint8_t functionCode);
  void shiftRxBuffer();
};

#endif  // SDF04D_H
