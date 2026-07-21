#ifndef SERIAL_SERIAL_RESULT_H
#define SERIAL_SERIAL_RESULT_H

#include <cstddef>

namespace serial
{

enum class Error
{
  Success = 0,
  Timeout,
  ShortWrite,
  WriteError,
  EndOfFile,
  ShortFrame,
  ReadError,
  WaitError,
  OpenError,
  BadHeader,
  WrongDeviceId,
  BadLength,
  WrongOpcodeOrAddress,
  BadChecksum,
  InvalidArgument,
  Interrupted,
  FileDescriptorOutOfRange,
};

struct Result
{
  Error error{Error::Success};
  std::size_t transferred{0};
  int system_error{0};

  bool ok() const { return error == Error::Success; }

  static Result Success(std::size_t transferred = 0)
  {
    return {Error::Success, transferred, 0};
  }
};

} // namespace serial

#endif // SERIAL_SERIAL_RESULT_H
