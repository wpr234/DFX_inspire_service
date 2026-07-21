#ifndef INSPIRE_H
#define INSPIRE_H

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <utility>

#include <eigen3/Eigen/Dense>

#include "SerialPort.h"
#include "serial/ISerialTransport.h"

namespace inspire
{

class InspireHand
{
public:
  using HandPosition = Eigen::Matrix<double, 6, 1>;
  using RawPosition = Eigen::Matrix<int16_t, 6, 1>;

  InspireHand(serial::ISerialTransport::SharedPtr transport = nullptr,
              id_t device_id = 0,
              std::chrono::milliseconds response_timeout = std::chrono::milliseconds(7))
  : id(static_cast<uint8_t>(device_id)),
    transport_(std::move(transport)),
    response_timeout_(response_timeout)
  {
    if(!transport_)
    {
      transport_ = std::make_shared<SerialPort>("/dev/ttyUSB0", B115200);
    }
  }

  serial::Result ChangeID(uint8_t before, uint8_t now)
  {
    std::array<uint8_t, 9> command{{0xEB, 0x90, before, 0x04, 0x12, 0xE8, 0x03, now, 0x00}};
    command.back() = CheckSum(command.data(), command.size());
    std::array<uint8_t, 9> response{};
    return Exchange(command.data(), command.size(), response.data(), response.size());
  }

  /**
   * @brief Set the finger position.
   *
   * This compatibility entry point retains the existing H1 conversion. G1
   * validates and clamps in floating point before calling SetPositionRaw().
   */
  int16_t SetPosition(const HandPosition& q)
  {
    RawPosition raw{RawPosition::Zero()};
    for(Eigen::Index i = 0; i < q.size(); ++i)
    {
      if(!std::isfinite(q(i)))
      {
        return LegacyCode({serial::Error::InvalidArgument, 0, 0});
      }
      const double normalized = std::clamp(q(i), 0.0, 1.0);
      raw(i) = static_cast<int16_t>(std::lround(normalized * 1000.0));
    }
    return LegacyCode(SetPositionRaw(raw));
  }

  /**
   * @brief Set an already validated position in the device's [0, 1000] units.
   */
  serial::Result SetPositionRaw(const RawPosition& raw)
  {
    for(Eigen::Index i = 0; i < raw.size(); ++i)
    {
      if(raw(i) < 0 || raw(i) > 1000)
      {
        return {serial::Error::InvalidArgument, 0, 0};
      }
    }

    std::array<uint8_t, 20> command{};
    command[0] = 0xEB;
    command[1] = 0x90;
    command[2] = id;
    command[3] = 0x0F;
    command[4] = 0x12;
    command[5] = 0xCE;
    command[6] = 0x05;
    for(Eigen::Index i = 0; i < raw.size(); ++i)
    {
      const std::size_t offset = 7 + static_cast<std::size_t>(i) * 2;
      command[offset] = static_cast<uint8_t>(raw(i) & 0xFF);
      command[offset + 1] = static_cast<uint8_t>((raw(i) >> 8) & 0xFF);
    }
    command.back() = CheckSum(command.data(), command.size());

    std::array<uint8_t, 9> response{};
    serial::Result result = Exchange(command.data(), command.size(), response.data(), response.size());
    if(!result.ok())
    {
      return result;
    }
    return ValidateWriteResponse(response);
  }

  /**
   * @brief Get the finger position.
   *
   * ID: pinky, ring, middle, index, thumb_bend, thumb_rotate
   */
  serial::Result GetPositionResult(HandPosition& q)
  {
    std::array<uint8_t, 9> command{{0xEB, 0x90, id, 0x04, 0x11, 0x0A, 0x06, 0x0C, 0x00}};
    command.back() = CheckSum(command.data(), command.size());

    std::array<uint8_t, 20> response{};
    serial::Result result = Exchange(command.data(), command.size(), response.data(), response.size());
    if(!result.ok())
    {
      return result;
    }
    result = ValidateReadResponse(response, 0x11, 0x0A, 0x06);
    if(!result.ok())
    {
      return result;
    }

    HandPosition validated{HandPosition::Zero()};
    for(Eigen::Index i = 0; i < validated.size(); ++i)
    {
      const std::size_t offset = 7 + static_cast<std::size_t>(i) * 2;
      const uint16_t value = static_cast<uint16_t>(response[offset]) |
        (static_cast<uint16_t>(response[offset + 1]) << 8);
      validated(i) = value / 1000.0;
    }
    q = validated;
    return serial::Result::Success(response.size());
  }

  int16_t GetPosition(HandPosition& q)
  {
    return LegacyCode(GetPositionResult(q));
  }

  serial::Result SetVelocity(int16_t v0, int16_t v1, int16_t v2, int16_t v3, int16_t v4, int16_t v5)
  {
    const std::array<int16_t, 6> values{{v0, v1, v2, v3, v4, v5}};
    return WriteSixValues(0xF2, 0x05, values);
  }

  serial::Result SetForce(uint16_t f0, uint16_t f1, uint16_t f2, uint16_t f3, uint16_t f4, uint16_t f5)
  {
    const std::array<uint16_t, 6> values{{f0, f1, f2, f3, f4, f5}};
    return WriteSixValues(0xDA, 0x05, values);
  }

  int16_t GetForce(Eigen::Matrix<double, 6, 1>& force)
  {
    std::array<uint8_t, 9> command{{0xEB, 0x90, id, 0x04, 0x11, 0x2E, 0x06, 0x0C, 0x00}};
    command.back() = CheckSum(command.data(), command.size());
    std::array<uint8_t, 20> response{};
    serial::Result result = Exchange(command.data(), command.size(), response.data(), response.size());
    if(result.ok())
    {
      result = ValidateReadResponse(response, 0x11, 0x2E, 0x06);
    }
    if(!result.ok())
    {
      return LegacyCode(result);
    }

    Eigen::Matrix<double, 6, 1> validated{Eigen::Matrix<double, 6, 1>::Zero()};
    for(Eigen::Index i = 0; i < validated.size(); ++i)
    {
      const std::size_t offset = 7 + static_cast<std::size_t>(i) * 2;
      const int16_t value = static_cast<int16_t>(static_cast<uint16_t>(response[offset]) |
        (static_cast<uint16_t>(response[offset + 1]) << 8));
      validated(i) = value / 1000.0 * 9.8;
    }
    force = validated;
    return 0;
  }

  serial::Result ClearError()
  {
    std::array<uint8_t, 9> command{{0xEB, 0x90, id, 0x04, 0x12, 0xEC, 0x03, 0x01, 0x00}};
    command.back() = CheckSum(command.data(), command.size());
    std::array<uint8_t, 9> response{};
    return Exchange(command.data(), command.size(), response.data(), response.size());
  }

  serial::Result Calibration()
  {
    std::array<uint8_t, 9> command{{0xEB, 0x90, id, 0x04, 0x12, 0x2F, 0x06, 0x01, 0x00}};
    command.back() = CheckSum(command.data(), command.size());
    const serial::Result write_result = serial::WriteAll(*transport_, command.data(), command.size());
    if(!write_result.ok())
    {
      return write_result;
    }

    std::array<uint8_t, 9> response{};
    const serial::Result first_read =
      serial::ReadExact(*transport_, response.data(), response.size(), Deadline());
    if(!first_read.ok())
    {
      return first_read;
    }
    sleep(10);
    return serial::ReadExact(*transport_, response.data(), response.size(), Deadline());
  }

  static uint8_t CheckSum(const uint8_t* data, std::size_t length)
  {
    uint8_t sum = 0;
    for(std::size_t i = 2; i + 1 < length; ++i)
    {
      sum = static_cast<uint8_t>(sum + data[i]);
    }
    return sum;
  }

  uint8_t id{1};

private:
  template<typename Value>
  serial::Result WriteSixValues(uint8_t address_low, uint8_t address_high,
                                const std::array<Value, 6>& values)
  {
    std::array<uint8_t, 20> command{};
    command[0] = 0xEB;
    command[1] = 0x90;
    command[2] = id;
    command[3] = 0x0F;
    command[4] = 0x12;
    command[5] = address_low;
    command[6] = address_high;
    for(std::size_t i = 0; i < values.size(); ++i)
    {
      command[7 + i * 2] = static_cast<uint8_t>(values[i] & 0xFF);
      command[8 + i * 2] = static_cast<uint8_t>((values[i] >> 8) & 0xFF);
    }
    command.back() = CheckSum(command.data(), command.size());
    std::array<uint8_t, 9> response{};
    return Exchange(command.data(), command.size(), response.data(), response.size());
  }

  serial::Result Exchange(const uint8_t* command, std::size_t command_length,
                          uint8_t* response, std::size_t response_length)
  {
    serial::Result result = serial::WriteAll(*transport_, command, command_length);
    if(!result.ok())
    {
      return result;
    }
    return serial::ReadExact(*transport_, response, response_length, Deadline());
  }

  serial::ISerialTransport::Deadline Deadline() const
  {
    return serial::ISerialTransport::Clock::now() + response_timeout_;
  }

  serial::Result ValidateWriteResponse(const std::array<uint8_t, 9>& response) const
  {
    if(response[0] != 0xEB || response[1] != 0x90)
    {
      return {serial::Error::BadHeader, response.size(), 0};
    }
    if(response[2] != id)
    {
      return {serial::Error::WrongDeviceId, response.size(), 0};
    }
    if(static_cast<std::size_t>(response[3]) + 5 != response.size())
    {
      return {serial::Error::BadLength, response.size(), 0};
    }
    if(response.back() != CheckSum(response.data(), response.size()))
    {
      return {serial::Error::BadChecksum, response.size(), 0};
    }
    return serial::Result::Success(response.size());
  }

  serial::Result ValidateReadResponse(const std::array<uint8_t, 20>& response,
                                      uint8_t opcode,
                                      uint8_t address_low,
                                      uint8_t address_high) const
  {
    if(response[0] != 0xEB || response[1] != 0x90)
    {
      return {serial::Error::BadHeader, response.size(), 0};
    }
    if(response[2] != id)
    {
      return {serial::Error::WrongDeviceId, response.size(), 0};
    }
    if(response[3] != 0x0F || static_cast<std::size_t>(response[3]) + 5 != response.size())
    {
      return {serial::Error::BadLength, response.size(), 0};
    }
    if(response[4] != opcode || response[5] != address_low || response[6] != address_high)
    {
      return {serial::Error::WrongOpcodeOrAddress, response.size(), 0};
    }
    if(response.back() != CheckSum(response.data(), response.size()))
    {
      return {serial::Error::BadChecksum, response.size(), 0};
    }
    return serial::Result::Success(response.size());
  }

  static int16_t LegacyCode(const serial::Result& result)
  {
    return static_cast<int16_t>(result.error);
  }

  serial::ISerialTransport::SharedPtr transport_;
  std::chrono::milliseconds response_timeout_;
};

} // namespace inspire

#endif // INSPIRE_H
