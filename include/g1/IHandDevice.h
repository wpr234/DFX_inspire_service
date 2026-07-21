#ifndef G1_IHAND_DEVICE_H
#define G1_IHAND_DEVICE_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>

#include <eigen3/Eigen/Dense>

#include "serial/SerialResult.h"

namespace g1
{

constexpr std::size_t kJointsPerHand = 6;
constexpr std::size_t kTotalJoints = 12;
constexpr std::size_t kRightStartIndex = 0;
constexpr std::size_t kLeftStartIndex = 6;

enum class HandJointIndex : std::size_t
{
  Pinky = 0,
  Ring = 1,
  Middle = 2,
  Index = 3,
  ThumbBend = 4,
  ThumbRotation = 5,
};

static_assert(static_cast<std::size_t>(HandJointIndex::Pinky) == 0);
static_assert(static_cast<std::size_t>(HandJointIndex::Ring) == 1);
static_assert(static_cast<std::size_t>(HandJointIndex::Middle) == 2);
static_assert(static_cast<std::size_t>(HandJointIndex::Index) == 3);
static_assert(static_cast<std::size_t>(HandJointIndex::ThumbBend) == 4);
static_assert(static_cast<std::size_t>(HandJointIndex::ThumbRotation) == 5);

using HandPosition = Eigen::Matrix<double, 6, 1>;
using HandPositionRaw = Eigen::Matrix<int16_t, 6, 1>;

struct HandPositionCommand
{
  HandPosition normalized{HandPosition::Zero()};
  HandPositionRaw raw{HandPositionRaw::Zero()};
};

// Convert normalized positions to the hand's [0, 1000] wire representation.
// Non-finite input rejects the complete hand command before any device call.
inline bool MakeHandPositionCommand(const double* input, HandPositionCommand& output)
{
  HandPositionCommand converted;
  for(std::size_t i = 0; i < kJointsPerHand; ++i)
  {
    if(!std::isfinite(input[i]))
    {
      return false;
    }

    const double normalized = std::clamp(input[i], 0.0, 1.0);
    converted.normalized(static_cast<Eigen::Index>(i)) = normalized;
    converted.raw(static_cast<Eigen::Index>(i)) =
      static_cast<int16_t>(std::lround(normalized * 1000.0));
  }

  output = converted;
  return true;
}

class IHandDevice
{
public:
  using SharedPtr = std::shared_ptr<IHandDevice>;

  virtual ~IHandDevice() = default;
  virtual serial::Result StartupResult() const { return serial::Result::Success(); }
  virtual serial::Result SetPosition(const HandPositionCommand& command) = 0;
  virtual serial::Result GetPosition(HandPosition& position) = 0;
};

// A deterministic in-memory hand used by --dry-run and offline tests.
class MockHandDevice final : public IHandDevice
{
public:
  serial::Result SetPosition(const HandPositionCommand& command) override
  {
    ++set_position_count_;
    last_command_ = command;
    if(set_position_error_ == serial::Error::Success)
    {
      position_ = command.normalized;
    }
    return {set_position_error_, 0, 0};
  }

  serial::Result GetPosition(HandPosition& position) override
  {
    ++get_position_count_;
    if(get_position_error_ != serial::Error::Success)
    {
      return {get_position_error_, 0, 0};
    }
    position = position_;
    return serial::Result::Success();
  }

  std::size_t set_position_count() const { return set_position_count_; }
  std::size_t get_position_count() const { return get_position_count_; }
  const HandPositionCommand& last_command() const { return last_command_; }

  void set_position_succeeds(bool value)
  {
    set_position_error_ = value ? serial::Error::Success : serial::Error::WriteError;
  }
  void get_position_succeeds(bool value)
  {
    get_position_error_ = value ? serial::Error::Success : serial::Error::ReadError;
  }
  void set_position_error(serial::Error error) { set_position_error_ = error; }
  void get_position_error(serial::Error error) { get_position_error_ = error; }
  void set_startup_error(serial::Error error) { startup_error_ = error; }
  serial::Result StartupResult() const override { return {startup_error_, 0, 0}; }

private:
  HandPosition position_{HandPosition::Zero()};
  HandPositionCommand last_command_{};
  std::size_t set_position_count_{0};
  std::size_t get_position_count_{0};
  serial::Error set_position_error_{serial::Error::Success};
  serial::Error get_position_error_{serial::Error::Success};
  serial::Error startup_error_{serial::Error::Success};
};

} // namespace g1

#endif // G1_IHAND_DEVICE_H
