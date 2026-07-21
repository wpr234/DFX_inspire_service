#ifndef G1_SERIAL_HAND_DEVICE_H
#define G1_SERIAL_HAND_DEVICE_H

#include <memory>
#include <string>
#include <utility>

#include "DeviceSetup.h"
#include "inspire.h"

namespace g1
{

class SerialHandDevice final : public IHandDevice
{
public:
  SerialHandDevice(const std::string& port, uint8_t id = 1)
  : SerialHandDevice(std::make_shared<SerialPort>(port, B115200), id)
  {}

  SerialHandDevice(serial::ISerialTransport::SharedPtr transport, uint8_t id = 1)
  : transport_(std::move(transport)),
    hand_(std::make_shared<inspire::InspireHand>(transport_, id))
  {}

  serial::Result SetPosition(const HandPositionCommand& command) override
  {
    return hand_->SetPositionRaw(command.raw);
  }

  serial::Result StartupResult() const override
  {
    return transport_ ? transport_->StartupResult()
                      : serial::Result{serial::Error::InvalidArgument, 0, 0};
  }

  serial::Result GetPosition(HandPosition& position) override
  {
    return hand_->GetPositionResult(position);
  }

private:
  serial::ISerialTransport::SharedPtr transport_;
  std::shared_ptr<inspire::InspireHand> hand_;
};

class DefaultHandDeviceFactory final : public IHandDeviceFactory
{
public:
  IHandDevice::SharedPtr CreateSerial(HandSide, const std::string& port) override
  {
    return std::make_shared<SerialHandDevice>(port, 1);
  }

  IHandDevice::SharedPtr CreateMock(HandSide) override
  {
    return std::make_shared<MockHandDevice>();
  }
};

} // namespace g1

#endif // G1_SERIAL_HAND_DEVICE_H
