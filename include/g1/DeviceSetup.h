#ifndef G1_DEVICE_SETUP_H
#define G1_DEVICE_SETUP_H

#include <stdexcept>
#include <string>

#include "Configuration.h"
#include "IHandDevice.h"

namespace g1
{

class IHandDeviceFactory
{
public:
  virtual ~IHandDeviceFactory() = default;
  virtual IHandDevice::SharedPtr CreateSerial(HandSide side, const std::string& port) = 0;
  virtual IHandDevice::SharedPtr CreateMock(HandSide side) = 0;
};

struct Devices
{
  IHandDevice::SharedPtr right;
  IHandDevice::SharedPtr left;
};

class DeviceStartupError final : public std::runtime_error
{
public:
  explicit DeviceStartupError(serial::Result result)
  : std::runtime_error("G1 hand device failed to start"), result_(result)
  {}

  const serial::Result& result() const { return result_; }

private:
  serial::Result result_;
};

inline void RequireReady(const IHandDevice::SharedPtr& device)
{
  if(!device)
  {
    throw DeviceStartupError({serial::Error::InvalidArgument, 0, 0});
  }
  const serial::Result result = device->StartupResult();
  if(!result.ok())
  {
    throw DeviceStartupError(result);
  }
}

inline Devices CreateDevices(const Configuration& config, IHandDeviceFactory& factory)
{
  Devices devices;

  // Keep this branch above every serial factory call: dry-run can only reach
  // CreateMock(), so it cannot construct SerialPort or invoke open/read/write.
  if(!config.left_only)
  {
    devices.right = config.dry_run
      ? factory.CreateMock(HandSide::Right)
      : factory.CreateSerial(HandSide::Right, config.right_port);
    RequireReady(devices.right);
  }

  devices.left = config.dry_run
    ? factory.CreateMock(HandSide::Left)
    : factory.CreateSerial(HandSide::Left, config.left_port);
  RequireReady(devices.left);

  return devices;
}

} // namespace g1

#endif // G1_DEVICE_SETUP_H
