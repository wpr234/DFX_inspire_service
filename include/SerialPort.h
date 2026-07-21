#ifndef SERIAL_PORT_H
#define SERIAL_PORT_H

#include <termios.h>
#include <sys/select.h>
#include <cerrno>
#include <chrono>
#include <string>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <iostream>
#include <memory>

#include "serial/ISerialTransport.h"

class SerialPort final : public serial::ISerialTransport
{
public:
  using SharedPtr = std::shared_ptr<SerialPort>;

  SerialPort(std::string port, speed_t baudrate, int timeout_ms = 2)
  {
    set_timeout(timeout_ms);
    Init(port, baudrate);
  }

  ~SerialPort()
  {
    if(fd_ >= 0)
    {
      ::close(fd_);
    }
  }

  serial::Result WriteSome(const uint8_t* data, std::size_t len) override
  {
    if(fd_ < 0)
    {
      return open_result_;
    }
    const ssize_t result = ::write(fd_, data, len);
    if(result > 0)
    {
      return serial::Result::Success(static_cast<std::size_t>(result));
    }
    if(result == 0)
    {
      return {serial::Error::ShortWrite, 0, 0};
    }
    if(errno == EINTR)
    {
      return {serial::Error::Interrupted, 0, EINTR};
    }
    return {serial::Error::WriteError, 0, errno};
  }

  serial::Result WaitReadable(Deadline deadline) override
  {
    if(fd_ < 0)
    {
      return open_result_;
    }
    if(fd_ >= FD_SETSIZE)
    {
      return {serial::Error::FileDescriptorOutOfRange, 0, 0};
    }

    const auto now = Clock::now();
    if(now >= deadline)
    {
      return {serial::Error::Timeout, 0, 0};
    }

    auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now);
    if(remaining.count() <= 0)
    {
      return {serial::Error::Timeout, 0, 0};
    }

    // select() may modify both fd_set and timeval. Recreate them for every
    // wait, including retries after EINTR.
    fd_set read_set;
    FD_ZERO(&read_set);
    FD_SET(fd_, &read_set);
    timeval timeout;
    timeout.tv_sec = static_cast<time_t>(remaining.count() / 1000000);
    timeout.tv_usec = static_cast<suseconds_t>(remaining.count() % 1000000);

    const int result = ::select(fd_ + 1, &read_set, nullptr, nullptr, &timeout);
    if(result > 0)
    {
      return serial::Result::Success();
    }
    if(result == 0)
    {
      return {serial::Error::Timeout, 0, 0};
    }
    if(errno == EINTR)
    {
      return {serial::Error::Interrupted, 0, EINTR};
    }
    return {serial::Error::WaitError, 0, errno};
  }

  serial::Result ReadSome(uint8_t* data, std::size_t len) override
  {
    if(fd_ < 0)
    {
      return open_result_;
    }
    const ssize_t result = ::read(fd_, data, len);
    if(result > 0)
    {
      return serial::Result::Success(static_cast<std::size_t>(result));
    }
    if(result == 0)
    {
      return {serial::Error::EndOfFile, 0, 0};
    }
    if(errno == EINTR)
    {
      return {serial::Error::Interrupted, 0, EINTR};
    }
    return {serial::Error::ReadError, 0, errno};
  }

  const serial::Result& open_result() const { return open_result_; }
  serial::Result StartupResult() const override { return open_result_; }

  void set_timeout(int timeout_ms) { timeout_ms_ = timeout_ms; }

private:
  void Init(const std::string& port, speed_t baudrate)
  {
    // Open serial port
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ < 0)
    {
      open_result_ = {serial::Error::OpenError, 0, errno};
      return;
    }

    // Set attributes
    struct termios option;
    memset(&option, 0, sizeof(option));
    if(tcgetattr(fd_, &option) != 0)
    {
      FailInitialization();
      return;
    }

    option.c_oflag = 0;
    option.c_lflag = 0;
    option.c_iflag = 0;

    if(cfsetispeed(&option, baudrate) != 0 || cfsetospeed(&option, baudrate) != 0)
    {
      FailInitialization();
      return;
    }

    option.c_cflag &= ~CSIZE;
    option.c_cflag |= CS8; // 8
    option.c_cflag &= ~PARENB; // no parity
    option.c_iflag &= ~INPCK; // no parity
    option.c_cflag &= ~CSTOPB; // 1 stop bit

    option.c_cc[VTIME] = 0;
    option.c_cc[VMIN] = 0;
    option.c_lflag |= CBAUDEX;

    if(tcflush(fd_, TCIFLUSH) != 0 || tcsetattr(fd_, TCSANOW, &option) != 0)
    {
      FailInitialization();
      return;
    }
    open_result_ = serial::Result::Success();
  }

  void FailInitialization()
  {
    const int saved_errno = errno;
    ::close(fd_);
    fd_ = -1;
    open_result_ = {serial::Error::OpenError, 0, saved_errno};
  }

  int fd_{-1};
  int timeout_ms_{2};
  serial::Result open_result_{serial::Error::OpenError, 0, 0};
};

#endif // SERIAL_PORT_H
