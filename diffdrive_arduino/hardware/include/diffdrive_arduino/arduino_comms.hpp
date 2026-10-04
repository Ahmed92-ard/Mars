#ifndef DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP
#define DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP

#include <sstream>
#include <libserial/SerialPort.h>
#include <iostream>

LibSerial::BaudRate convert_baud_rate(int baud_rate)
{
  switch (baud_rate)
  {
    case 9600: return LibSerial::BaudRate::BAUD_9600;
    case 38400: return LibSerial::BaudRate::BAUD_38400;
    case 57600: return LibSerial::BaudRate::BAUD_57600;
    case 115200: return LibSerial::BaudRate::BAUD_115200;
    case 230400: return LibSerial::BaudRate::BAUD_230400;
    default:
      return LibSerial::BaudRate::BAUD_115200;
  }
}

class ArduinoComms
{
public:
  ArduinoComms() = default;

  void connect(const std::string &serial_device, int32_t baud_rate, int32_t timeout_ms)
  {
    timeout_ms_ = timeout_ms;
    serial_conn_.Open(serial_device);
    serial_conn_.SetBaudRate(convert_baud_rate(baud_rate));
  }

  void disconnect()
  {
    serial_conn_.Close();
  }

  bool connected() const
  {
    return serial_conn_.IsOpen();
  }

  // Modified to be non-blocking for "fire and forget" commands
  void send_msg(const std::string &msg_to_send)
  {
    serial_conn_.Write(msg_to_send);
  }

  // NEW: Optimized reader that grabs the stream from Arduino
  void read_encoder_values(int &val_1, int &val_2)
  {
    std::string response = "";

    // Only read if data is actually there to avoid blocking the ROS loop
    if (serial_conn_.IsDataAvailable())
    {
      try
      {
        // Arduino sends "L R\r\n" every 33ms automatically
        serial_conn_.ReadLine(response, '\n', 10);

        if (!response.empty())
        {
          std::stringstream ss(response);
          ss >> val_1 >> val_2;
        }
      }
      catch (const LibSerial::ReadTimeout&)
      {
        // If we timeout, we just leave val_1 and val_2 as they were
      }
    }
  }

  void set_motor_values(int val_1, int val_2)
  {
    std::stringstream ss;
    ss << "m " << val_1 << " " << val_2 << "\r";
    send_msg(ss.str());
  }

  void set_pid_values(int k_p, int k_d, int k_i, int k_o)
  {
    std::stringstream ss;
    ss << "u " << k_p << ":" << k_d << ":" << k_i << ":" << k_o << "\r";
    send_msg(ss.str());
  }

private:
    LibSerial::SerialPort serial_conn_;
    int timeout_ms_;
};

#endif // DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP
