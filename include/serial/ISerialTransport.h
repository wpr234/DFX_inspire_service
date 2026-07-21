#ifndef SERIAL_ISERIAL_TRANSPORT_H
#define SERIAL_ISERIAL_TRANSPORT_H

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "SerialResult.h"

namespace serial
{

class ISerialTransport
{
public:
  using SharedPtr = std::shared_ptr<ISerialTransport>;
  using Clock = std::chrono::steady_clock;
  using Deadline = Clock::time_point;

  virtual ~ISerialTransport() = default;

  virtual Result StartupResult() const { return Result::Success(); }
  virtual Result WriteSome(const uint8_t* data, std::size_t length) = 0;
  virtual Result WaitReadable(Deadline deadline) = 0;
  virtual Result ReadSome(uint8_t* data, std::size_t length) = 0;
};

inline Result WriteAll(ISerialTransport& transport, const uint8_t* data, std::size_t length)
{
  if((data == nullptr && length != 0) || length == 0)
  {
    return {Error::InvalidArgument, 0, 0};
  }

  std::size_t written = 0;
  while(written < length)
  {
    Result result = transport.WriteSome(data + written, length - written);
    if(result.error == Error::Interrupted)
    {
      continue;
    }
    if(!result.ok())
    {
      result.transferred = written;
      return result;
    }
    if(result.transferred == 0 || result.transferred > length - written)
    {
      return {Error::ShortWrite, written, 0};
    }
    written += result.transferred;
  }

  return Result::Success(written);
}

inline Result ReadExact(ISerialTransport& transport,
                        uint8_t* data,
                        std::size_t length,
                        ISerialTransport::Deadline deadline)
{
  if((data == nullptr && length != 0) || length == 0)
  {
    return {Error::InvalidArgument, 0, 0};
  }

  std::size_t received = 0;
  while(received < length)
  {
    Result wait_result = transport.WaitReadable(deadline);
    if(wait_result.error == Error::Interrupted)
    {
      continue;
    }
    if(wait_result.error == Error::Timeout)
    {
      return {received == 0 ? Error::Timeout : Error::ShortFrame, received, 0};
    }
    if(!wait_result.ok())
    {
      wait_result.transferred = received;
      return wait_result;
    }

    Result read_result = transport.ReadSome(data + received, length - received);
    if(read_result.error == Error::Interrupted)
    {
      continue;
    }
    if(read_result.error == Error::EndOfFile ||
       (read_result.ok() && read_result.transferred == 0))
    {
      return {Error::EndOfFile, received, read_result.system_error};
    }
    if(!read_result.ok())
    {
      read_result.transferred = received;
      return read_result;
    }
    if(read_result.transferred > length - received)
    {
      return {Error::ReadError, received, 0};
    }
    received += read_result.transferred;
  }

  return Result::Success(received);
}

} // namespace serial

#endif // SERIAL_ISERIAL_TRANSPORT_H
