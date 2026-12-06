#ifndef ABBAuroraSerial_h
#define ABBAuroraSerial_h
#include <cstdint>
#include <string>
#include <termios.h>
#include <gpiod.h>

/** @brief Low level serial methods

  Methods to handle the serial communication between host and device

  */
class ABBAuroraSerial {
public:
  /** @brief Default constructor

    Sets the log level of the class

    @param log set log level
    @param gpio_chip The GPIO chip number, optional, default is -1 (no GPIO control).
    @param gpio_line The GPIO line number, optional, default is -1 (no GPIO control).
    */
  ABBAuroraSerial(
    const unsigned char &log,
    int gpio_chip = -1,
    int gpio_line = -1
  );

  /** @brief Default destructor

    Closes the serial port and deletes the serial object

    */
  ~ABBAuroraSerial();

  /** @brief Begin communication

    Opens the serial port and sets communication parameters

    @param device The serial device, i.e. /dev/ttyUSB0
    @param baudrate The serial baud rate
    // TODO: Change baudrate to be an unsigned int, for cross-platform compatibility.
    */
  [[nodiscard]]
  bool Begin(const std::string &device, const speed_t& baudrate);

  /** @brief Read bytes

    Read bytes available in the input buffer

    @param buffer Buffer to store the bytes
    @param length Number of bytes to read
    */
  [[nodiscard]]
  int ReadBytes(uint8_t *buffer, const int &length);

  /** @brief Write bytes

    Transmit bytes to the device

    @param buffer Buffer with bytes to send
    @param length Number of bytes to send
    */
  [[nodiscard]]
  int WriteBytes(uint8_t const *buffer, const int &length);

  /** @brief Flush buffers

    Flushes/discards data which is written but not transmitted and/or data
    which is received but not read by the user

    */
  void Flush(void) const;

  /** @brief Return word

    Construct a word (2 bytes) from two single bytes

    @param msb Most significant (left) byte
    @param lsb Least significant (right) byte
    */
  [[nodiscard]] uint16_t Word(const uint8_t &msb, const uint8_t &lsb) const;

  /** @brief Calculate checksum

    Calculate a CCITT CRC 16 checksum

    @param data Buffer with data
    @param offset Start calucation at an offset
    @param count Number of bytes to include
    */
  uint16_t Crc16(uint8_t *data, const int &offset, const int &count) const;

  /** @brief Return low byte

    Return the least significant (low) byte of a word

    @param bytes Word to convert
    */
  uint8_t LowByte(const uint16_t &bytes) const;

  /** @brief Return high byte

    Return the most significant (high) byte of a word

    @param bytes Word to convert
    */
  uint8_t HighByte(const uint16_t &bytes) const;

  /** @brief Get error message

    Returns the error message of a failure

    */
  [[nodiscard]]
  std::string GetErrorMessage();

private:
  int SerialPort = -1;           ///< Serial port number
  std::string ErrorMessage; ///< Error message string
  unsigned char Log;        ///< Log level


  /** @brief Close the serial port

    Closes the serial port and releases the device lock

    */
  void Close() noexcept;

  // RS-485 control for GPIO devices
  int rs485_gpio_chip_ = -1;
  int rs485_gpio_line_ = -1;
  gpiod_chip* rs485_chip_ = nullptr;
  gpiod_line_request* rs485_request_ = nullptr;
  /** @brief Initialize RS-485 control

    Initializes the RS-485 control for GPIO devices.

    @return true if successful, false otherwise.
    */
  [[nodiscard]]
  bool InitializeRs485Control();


  /** @brief Close RS-485 control

    Closes the RS-485 control for GPIO devices,
    releasing the GPIO line and closing the GPIO chip.

    */
  void CloseRs485Control();

  /** @brief Set transmit mode

    Sets the RS-485 to transmit mode.

    @return true if successful, false otherwise.
    */
  bool SetTransmitMode();

  /** @brief Set receive mode

    Sets the RS-485 to receive mode.

    @return true if successful, false otherwise.
    */
  bool SetReceiveMode();

};

#endif
