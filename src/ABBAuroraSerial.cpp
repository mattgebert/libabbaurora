#include "ABBAuroraSerial.h"
#include "ABBAuroraEnums.h"
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <chrono>

//----------------------------------------------------------------
// ABBAuroraSerial class methods
//----------------------------------------------------------------

ABBAuroraSerial::ABBAuroraSerial(
  const unsigned char &log,
  int gpio_chip,
  int gpio_line
) : Log(log), 
    rs485_gpio_chip_(gpio_chip), rs485_gpio_line_(gpio_line) 
    {};

ABBAuroraSerial::~ABBAuroraSerial(void) {
    Close();
}

void ABBAuroraSerial::Close() noexcept
{
  CloseRs485Control();
  if (SerialPort >= 0) {
    ioctl(SerialPort, TIOCNXCL);
    close(SerialPort);
    SerialPort = -1;
  }
}

bool ABBAuroraSerial::Begin(const std::string &device,
                            const speed_t& baudrate) {
  Close();
  if (device.empty()) {
    ErrorMessage = "Serial device argument empty";
    return false;
  }

  SerialPort = open(device.c_str(), O_RDWR | O_NOCTTY);
  if (SerialPort < 0) {
    ErrorMessage = std::string("Error opening device ") + device + ": " +
                   strerror(errno) + " (" + std::to_string(errno) + ")";
    Close();
    return false;
  }

  // If GPIO control is requested, initialize RS-485 control.
  if (rs485_gpio_chip_ >= 0 && rs485_gpio_line_ >= 0) {
    if (!InitializeRs485Control()) {
      ErrorMessage = "Failed to initialize RS-485 control.";
      Close();
      return false;
    }
    // Initialise to receive mode (inactive) after opening the serial port.
    if (!SetReceiveMode()) {
      ErrorMessage = "Failed to set RS-485 to receive mode.";
      Close();
      return false;
    }
  }

  int ret = ioctl(SerialPort, TIOCEXCL);
  if (ret < 0) {
    ErrorMessage = std::string("Error getting device lock on") + device + ": " +
                   strerror(errno) + " (" + std::to_string(errno) + ")";
    Close();
    return false;
  }

  struct termios serial_port_settings;

  memset(&serial_port_settings, 0, sizeof(serial_port_settings));
  ret = tcgetattr(SerialPort, &serial_port_settings);
  if (ret) {
    ErrorMessage = std::string("Error getting serial port attributes: ") +
                   strerror(errno) + " (" + std::to_string(errno) + ")";
    Close();
    return false;
  }

  cfmakeraw(&serial_port_settings);

  // configure serial port
  // speed: 19200 baud, data bits: 8, stop bits: 1, parity: no
  cfsetispeed(&serial_port_settings, baudrate);
  cfsetospeed(&serial_port_settings, baudrate);

  // set vmin and vtime for non-blocking read
  // vmin: read() returns when x byte(s) are available
  // vtime: wait for up to x * 0.1 second between characters
  serial_port_settings.c_cc[VMIN] = 0;
  serial_port_settings.c_cc[VTIME] = 0;

  ret = tcsetattr(SerialPort, TCSANOW, &serial_port_settings);
  if (ret != 0) {
    ErrorMessage = std::string("Error setting serial port attributes: ") +
                   strerror(errno) + " (" + std::to_string(errno) + ")";
    Close();
    return false;
  }
  if (tcflush(SerialPort, TCIOFLUSH) != 0) {
    ErrorMessage = std::string("Error flushing serial port: ") +
                   strerror(errno) + " (" + std::to_string(errno) + ")";
    Close();
    return false;
  }

  return true;
}

int ABBAuroraSerial::ReadBytes(uint8_t *buffer, const int &length) {
  if (SerialPort < 0) {
    ErrorMessage = "Serial port not open";
    return -1;
  }
  int bytes_received, retval, iterations = 0;
  const int max_iterations = 1000;
  // std::chrono::steady_clock::time_point begin =
  // std::chrono::steady_clock::now();

  while (iterations < max_iterations) {
    int bytes_available;
    retval = ioctl(SerialPort, FIONREAD, &bytes_available);
    if (retval < 0) {
      ErrorMessage = "Serial FIONREAD ioctl failed";
      return -1;
    }
    // intercharacter delay: 1 / baud rate * 1e6 = 52 µs
    std::this_thread::sleep_for(std::chrono::microseconds(50));
    if (bytes_available >= length)
      break;
    iterations++;
  }
  // std::chrono::steady_clock::time_point end =
  // std::chrono::steady_clock::now(); std::cout << "Time difference = " <<
  // std::chrono::duration_cast<std::chrono::microseconds>(end - begin).count()
  // << "[µs]" << std::endl; std::cout << "Iterations: " << iterations <<
  // std::endl;

  if (iterations == max_iterations) {
    ErrorMessage = "Timeout, inverter could not be reached";
    return -1;
  }

  bytes_received = read(SerialPort, buffer, length);
  if (bytes_received < 0) {
    ErrorMessage = "Read on serial device failed";
    return -1;
  }

  if (Log & static_cast<unsigned char>(LogLevelEnum::SERIAL)) {
    std::cout << "Receive: ";
    for (int i = 0; i < length; ++i) {
      std::cout << std::uppercase << std::hex << std::setfill('0')
                << std::setw(2) << (((int)buffer[i]) & 0xFF) << " ";
    }
    std::cout << std::endl;
  }

  return bytes_received;
}

int ABBAuroraSerial::WriteBytes(uint8_t const *buffer, const int &length) {
  if (SerialPort < 0) {
    ErrorMessage = "Serial port not open";
    return -1;
  }
  int bytes_sent = 0;

  if (rs485_request_ != nullptr) {
    if (!SetTransmitMode()) {
      ErrorMessage = "Failed to enable RS-485 transmit mode";
      return -1;
    }
  }

  bytes_sent = write(SerialPort, buffer, length);
  if (bytes_sent < 0) {
    ErrorMessage = "Write on serial device failed";
    return -1;
  }
  if (tcdrain(SerialPort) < 0) {
    const int err = errno;
    SetReceiveMode(); // Attempt to set receive mode even if drain fails
    ErrorMessage =
        std::string("Serial drain failed: ") +
        strerror(err);
    return -1;
  }
  if (rs485_request_ != nullptr) {
    if (!SetReceiveMode()) {
      ErrorMessage = "Failed to enable RS-485 receive mode";
      return -1;
    }
  }

  if (Log & static_cast<unsigned char>(LogLevelEnum::SERIAL)) {
    std::cout << "Send:    ";
    for (int i = 0; i < length; ++i) {
      std::cout << std::uppercase << std::hex << std::setfill('0')
                << std::setw(2) << (((int)buffer[i]) & 0xFF) << " ";
    }
    std::cout << std::endl;
  }

  return bytes_sent;
}

void ABBAuroraSerial::Flush(void) const { 
  if (SerialPort < 0) {
    // ErrorMessage = "Serial port not open";
    return;
  }
  tcflush(SerialPort, TCIOFLUSH); 
}

uint16_t ABBAuroraSerial::Word(const uint8_t &msb, const uint8_t &lsb) const {
  return ((msb & 0xFF) << 8) | lsb;
}

/* 
  Cyclic Redundancy Check (CRC).
  CRC-16/X-25 (also known as CRC-16/IBM-SDLC or CRC-16/ISO-HDLC).
*/
uint16_t ABBAuroraSerial::Crc16(uint8_t *data, const int &offset,
                                const int &count) const {
  // High and low bytes of the CRC-16-CCITT checksum are initialized to 0xFF.
  uint8_t BccLo = 0xFF;
  uint8_t BccHi = 0xFF;

  for (int i = offset; i < (offset + count); i++) {
    // Specific bitshifts relating to 0x1021 polynomial.
    uint8_t New = data[i] ^ BccLo;
    uint8_t Tmp = New << 4;
    New = Tmp ^ New; // XOR
    Tmp = New >> 5;
    BccLo = BccHi;
    BccHi = New ^ Tmp;
    Tmp = New << 3;
    BccLo = BccLo ^ Tmp;
    Tmp = New >> 4;
    BccLo = BccLo ^ Tmp;
  }

  return Word(~BccHi, ~BccLo);
}

uint8_t ABBAuroraSerial::LowByte(const uint16_t &bytes) const {
  return static_cast<uint8_t>(bytes);
}

uint8_t ABBAuroraSerial::HighByte(const uint16_t &bytes) const {
  return static_cast<uint8_t>((bytes >> 8) & 0xFF);
}

std::string ABBAuroraSerial::GetErrorMessage(void) { return ErrorMessage; }


//----------------------------------------------------------------
// RS-485 control for GPIO devices
//----------------------------------------------------------------

bool ABBAuroraSerial::InitializeRs485Control() {
  // Check if already open
  if (rs485_chip_ != nullptr) {
    ErrorMessage = "RS-485 chip already selected";
    return false;
  }
  if (rs485_request_ != nullptr) {
    ErrorMessage = "RS-485 pin already requested";
    return false;
  }
  if (rs485_gpio_chip_ >= 0 && rs485_gpio_line_ >= 0) {

    // gpiod 2.x requires a string path 
    std::string chip_path = "/dev/gpiochip" + std::to_string(rs485_gpio_chip_);
    rs485_chip_ = gpiod_chip_open(chip_path.c_str());
    if (!rs485_chip_) {
      ErrorMessage = "Failed to open GPIO chip " + std::to_string(rs485_gpio_chip_);
      return false;
    }

    // 1. Configure the line settings (output, initial value = inactive/0)
    struct gpiod_line_settings *settings = gpiod_line_settings_new();
    gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(settings, GPIOD_LINE_VALUE_INACTIVE);

    // 2. Set settings for the specific line offset
    struct gpiod_line_config *line_cfg = gpiod_line_config_new();
    unsigned int offset = static_cast<unsigned int>(rs485_gpio_line_);
    gpiod_line_config_add_line_settings(line_cfg, &offset, 1, settings);

    // 3. Configure the consumer label for the request
    struct gpiod_request_config *req_cfg = gpiod_request_config_new();
    gpiod_request_config_set_consumer(req_cfg, "rs485_de&re_control");

    // 4. Request the line
    rs485_request_ = gpiod_chip_request_lines(rs485_chip_, req_cfg, line_cfg);

    // 5. Free the temporary config structs (safe to do immediately after requesting)
    gpiod_request_config_free(req_cfg);
    gpiod_line_config_free(line_cfg);
    gpiod_line_settings_free(settings);

    if (!rs485_request_) {
      ErrorMessage = "Failed to request GPIO line " + std::to_string(rs485_gpio_line_) +
                    " on chip " + std::to_string(rs485_gpio_chip_);
      CloseRs485Control();
      return false;
    }
  }
  return true;
}

void ABBAuroraSerial::CloseRs485Control() {
  if (rs485_request_) {
    gpiod_line_request_release(rs485_request_);
    rs485_request_ = nullptr;
  }
  if (rs485_chip_) {
    gpiod_chip_close(rs485_chip_);
    rs485_chip_ = nullptr;
  }
}

bool ABBAuroraSerial::SetTransmitMode() {
  if (rs485_request_ == nullptr) {
    // RS-485 GPIO control not enabled, do nothing.
    ErrorMessage = "RS-485 GPIO control not enabled, cannot set transmit mode.";
    return false;
  } else {
    return gpiod_line_request_set_value(
      rs485_request_, 
      static_cast<unsigned int>(rs485_gpio_line_),
      GPIOD_LINE_VALUE_ACTIVE
    ) == 0; // set_value returns 0 on success, -1 on failure
  }
}

bool ABBAuroraSerial::SetReceiveMode() {
  if (rs485_request_ == nullptr) {
    // RS-485 GPIO control not enabled, do nothing.
    ErrorMessage = "RS-485 GPIO control not enabled, cannot set receive mode.";
    return false;
  } else {
    return gpiod_line_request_set_value(
      rs485_request_, 
      static_cast<unsigned int>(rs485_gpio_line_),
      GPIOD_LINE_VALUE_INACTIVE
    ) == 0; // set_value returns 0 on success, -1 on failure
  }
}