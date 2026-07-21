#include "g1/G1ControlCore.h"
#include "g1/SerialHandDevice.h"
#include "inspire.h"
#include "serial/FakeSerialTransport.h"
#include "serial/ISerialTransport.h"

#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <vector>

namespace
{

int failures = 0;

#define CHECK_TRUE(expression) CheckTrue((expression), #expression, __FILE__, __LINE__)

void CheckTrue(bool value, const char* expression, const char* file, int line)
{
  if(!value)
  {
    ++failures;
    std::cerr << file << ':' << line << ": check failed: " << expression << '\n';
  }
}

bool Near(double lhs, double rhs)
{
  return std::abs(lhs - rhs) < 1e-12;
}

template<std::size_t Size>
std::vector<uint8_t> Bytes(const std::array<uint8_t, Size>& frame,
                           std::size_t begin = 0,
                           std::size_t end = Size)
{
  return std::vector<uint8_t>(frame.begin() + static_cast<std::ptrdiff_t>(begin),
                              frame.begin() + static_cast<std::ptrdiff_t>(end));
}

std::array<uint8_t, 20> PositionResponse(uint8_t id = 1)
{
  std::array<uint8_t, 20> response{};
  response[0] = 0xEB;
  response[1] = 0x90;
  response[2] = id;
  response[3] = 0x0F;
  response[4] = 0x11;
  response[5] = 0x0A;
  response[6] = 0x06;
  const std::array<uint16_t, 6> values{{100, 200, 300, 400, 500, 600}};
  for(std::size_t i = 0; i < values.size(); ++i)
  {
    response[7 + i * 2] = static_cast<uint8_t>(values[i] & 0xFF);
    response[8 + i * 2] = static_cast<uint8_t>((values[i] >> 8) & 0xFF);
  }
  response.back() = inspire::InspireHand::CheckSum(response.data(), response.size());
  return response;
}

std::array<uint8_t, 9> WriteResponse(uint8_t id = 1)
{
  // The existing protocol uses a nine-byte response and the same header,
  // ID/length/checksum layout. No undocumented status-byte meaning is assumed.
  std::array<uint8_t, 9> response{{0xEB, 0x90, id, 0x04, 0x12, 0xCE, 0x05, 0x00, 0x00}};
  response.back() = inspire::InspireHand::CheckSum(response.data(), response.size());
  return response;
}

inspire::InspireHand::RawPosition HalfRawPosition()
{
  return inspire::InspireHand::RawPosition::Constant(500);
}

void TestCompleteWrite()
{
  serial::FakeSerialTransport fake;
  const std::array<uint8_t, 5> data{{1, 2, 3, 4, 5}};
  const serial::Result result = serial::WriteAll(fake, data.data(), data.size());
  CHECK_TRUE(result.error == serial::Error::Success);
  CHECK_TRUE(result.transferred == data.size());
  CHECK_TRUE(fake.written_bytes() == std::vector<uint8_t>(data.begin(), data.end()));
  CHECK_TRUE(fake.write_api_calls() == 1);
}

void TestMultipleShortWritesThenSuccess()
{
  serial::FakeSerialTransport fake;
  fake.QueueWriteSuccess(2);
  fake.QueueWriteSuccess(1);
  fake.QueueWriteSuccess(3);
  const std::array<uint8_t, 6> data{{1, 2, 3, 4, 5, 6}};
  const serial::Result result = serial::WriteAll(fake, data.data(), data.size());
  CHECK_TRUE(result.error == serial::Error::Success);
  CHECK_TRUE(result.transferred == data.size());
  CHECK_TRUE(fake.write_api_calls() == 3);
  CHECK_TRUE(fake.written_bytes() == std::vector<uint8_t>(data.begin(), data.end()));
}

void TestWriteErrorAfterPartialWrite()
{
  serial::FakeSerialTransport fake;
  fake.QueueWriteSuccess(3);
  fake.QueueWriteError(EIO);
  const std::array<uint8_t, 6> data{{1, 2, 3, 4, 5, 6}};
  const serial::Result result = serial::WriteAll(fake, data.data(), data.size());
  CHECK_TRUE(result.error == serial::Error::WriteError);
  CHECK_TRUE(result.transferred == 3);
  CHECK_TRUE(result.system_error == EIO);
}

void TestWriteInterruptedThenSuccess()
{
  serial::FakeSerialTransport fake;
  fake.QueueWriteInterrupted();
  const std::array<uint8_t, 3> data{{7, 8, 9}};
  const serial::Result result = serial::WriteAll(fake, data.data(), data.size());
  CHECK_TRUE(result.error == serial::Error::Success);
  CHECK_TRUE(fake.write_api_calls() == 2);
}

void TestWriteZeroIsShortWrite()
{
  serial::FakeSerialTransport fake;
  fake.QueueWriteZero();
  const uint8_t data = 1;
  const serial::Result result = serial::WriteAll(fake, &data, 1);
  CHECK_TRUE(result.error == serial::Error::ShortWrite);
  CHECK_TRUE(result.transferred == 0);
}

void TestPositionWriteFailureStopsBeforeRead()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueWriteSuccess(5);
  fake->QueueWriteError(EIO);
  inspire::InspireHand hand(fake, 1);
  const serial::Result result = hand.SetPositionRaw(HalfRawPosition());
  CHECK_TRUE(result.error == serial::Error::WriteError);
  CHECK_TRUE(result.transferred == 5);
  CHECK_TRUE(fake->wait_api_calls() == 0);
  CHECK_TRUE(fake->read_api_calls() == 0);
}

void TestLegacySetPositionRejectsNonFiniteWithoutWrite()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  position(2) = std::numeric_limits<double>::quiet_NaN();
  CHECK_TRUE(hand.SetPosition(position) ==
             static_cast<int16_t>(serial::Error::InvalidArgument));
  CHECK_TRUE(fake->write_api_calls() == 0);

  position.setZero();
  position(4) = std::numeric_limits<double>::infinity();
  CHECK_TRUE(hand.SetPosition(position) ==
             static_cast<int16_t>(serial::Error::InvalidArgument));
  CHECK_TRUE(fake->write_api_calls() == 0);
}

void TestLegacySetPositionPropagatesTransportError()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueWriteError(EIO);
  inspire::InspireHand hand(fake, 1);
  const inspire::InspireHand::HandPosition position =
    inspire::InspireHand::HandPosition::Constant(0.5);
  CHECK_TRUE(hand.SetPosition(position) ==
             static_cast<int16_t>(serial::Error::WriteError));
  CHECK_TRUE(fake->wait_api_calls() == 0);
  CHECK_TRUE(fake->read_api_calls() == 0);
}

void TestCompletePositionResponse()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(PositionResponse()));
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  const serial::Result result = hand.GetPositionResult(position);
  CHECK_TRUE(result.error == serial::Error::Success);
  for(Eigen::Index i = 0; i < position.size(); ++i)
  {
    CHECK_TRUE(Near(position(i), (static_cast<double>(i) + 1.0) / 10.0));
  }
}

void TestFragmentedPositionResponseUsesOneDeadline()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  const auto response = PositionResponse();
  fake->QueueReadChunk(Bytes(response, 0, 3));
  fake->QueueReadChunk(Bytes(response, 3, 11));
  fake->QueueReadChunk(Bytes(response, 11, 20));
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  const serial::Result result = hand.GetPositionResult(position);
  CHECK_TRUE(result.error == serial::Error::Success);
  CHECK_TRUE(fake->read_api_calls() == 3);
  CHECK_TRUE(fake->observed_deadlines().size() == 3);
  for(const auto& deadline : fake->observed_deadlines())
  {
    CHECK_TRUE(deadline == fake->observed_deadlines().front());
  }
}

void TestWaitAndReadInterruptedThenSuccess()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueWaitInterrupted();
  fake->QueueReadInterrupted();
  fake->QueueReadChunk(Bytes(PositionResponse()));
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  const serial::Result result = hand.GetPositionResult(position);
  CHECK_TRUE(result.error == serial::Error::Success);
  CHECK_TRUE(fake->wait_api_calls() == 3);
  CHECK_TRUE(fake->read_api_calls() == 2);
}

void TestTotalTimeout()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueWaitTimeout();
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  const serial::Result result = hand.GetPositionResult(position);
  CHECK_TRUE(result.error == serial::Error::Timeout);
  CHECK_TRUE(result.transferred == 0);
}

void TestEndOfFile()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueEndOfFile();
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  const serial::Result result = hand.GetPositionResult(position);
  CHECK_TRUE(result.error == serial::Error::EndOfFile);
}

void TestWaitAndReadErrorsRemainDistinct()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueWaitError(EBADF);
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  serial::Result result = hand.GetPositionResult(position);
  CHECK_TRUE(result.error == serial::Error::WaitError);
  CHECK_TRUE(result.system_error == EBADF);

  fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadError(EIO);
  inspire::InspireHand second_hand(fake, 1);
  result = second_hand.GetPositionResult(position);
  CHECK_TRUE(result.error == serial::Error::ReadError);
  CHECK_TRUE(result.system_error == EIO);
}

void TestShortFrame()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  const auto response = PositionResponse();
  fake->QueueReadChunk(Bytes(response, 0, 10));
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  const serial::Result result = hand.GetPositionResult(position);
  CHECK_TRUE(result.error == serial::Error::ShortFrame);
  CHECK_TRUE(result.transferred == 10);
}

void TestBadHeader()
{
  auto response = PositionResponse();
  response[0] = 0x00;
  response.back() = inspire::InspireHand::CheckSum(response.data(), response.size());
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(response));
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  CHECK_TRUE(hand.GetPositionResult(position).error == serial::Error::BadHeader);
}

void TestWrongDeviceId()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(PositionResponse(2)));
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  CHECK_TRUE(hand.GetPositionResult(position).error == serial::Error::WrongDeviceId);
}

void TestBadLength()
{
  auto response = PositionResponse();
  response[3] = 0x0E;
  response.back() = inspire::InspireHand::CheckSum(response.data(), response.size());
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(response));
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  CHECK_TRUE(hand.GetPositionResult(position).error == serial::Error::BadLength);
}

void TestWrongOpcodeOrAddress()
{
  auto response = PositionResponse();
  response[4] = 0x12;
  response.back() = inspire::InspireHand::CheckSum(response.data(), response.size());
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(response));
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  CHECK_TRUE(hand.GetPositionResult(position).error == serial::Error::WrongOpcodeOrAddress);

  response = PositionResponse();
  response[5] = 0x0B;
  response.back() = inspire::InspireHand::CheckSum(response.data(), response.size());
  fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(response));
  inspire::InspireHand second_hand(fake, 1);
  CHECK_TRUE(second_hand.GetPositionResult(position).error == serial::Error::WrongOpcodeOrAddress);
}

void TestBadChecksum()
{
  auto response = PositionResponse();
  response.back() ^= 0xFF;
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(response));
  inspire::InspireHand hand(fake, 1);
  inspire::InspireHand::HandPosition position{inspire::InspireHand::HandPosition::Zero()};
  CHECK_TRUE(hand.GetPositionResult(position).error == serial::Error::BadChecksum);
}

void TestPositionWriteResponseValidation()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(WriteResponse()));
  inspire::InspireHand hand(fake, 1);
  CHECK_TRUE(hand.SetPositionRaw(HalfRawPosition()).error == serial::Error::Success);
  CHECK_TRUE(fake->written_bytes().size() == 20);

  auto bad_response = WriteResponse();
  bad_response.back() ^= 0x01;
  fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(bad_response));
  inspire::InspireHand bad_hand(fake, 1);
  CHECK_TRUE(bad_hand.SetPositionRaw(HalfRawPosition()).error == serial::Error::BadChecksum);

  fake = std::make_shared<serial::FakeSerialTransport>();
  const auto response = WriteResponse();
  fake->QueueReadChunk(Bytes(response, 0, 5));
  inspire::InspireHand short_hand(fake, 1);
  CHECK_TRUE(short_hand.SetPositionRaw(HalfRawPosition()).error == serial::Error::ShortFrame);

  auto header_response = WriteResponse();
  header_response[1] = 0x00;
  header_response.back() = inspire::InspireHand::CheckSum(header_response.data(), header_response.size());
  fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(header_response));
  inspire::InspireHand header_hand(fake, 1);
  CHECK_TRUE(header_hand.SetPositionRaw(HalfRawPosition()).error == serial::Error::BadHeader);

  fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(WriteResponse(2)));
  inspire::InspireHand id_hand(fake, 1);
  CHECK_TRUE(id_hand.SetPositionRaw(HalfRawPosition()).error == serial::Error::WrongDeviceId);

  auto length_response = WriteResponse();
  length_response[3] = 0x03;
  length_response.back() = inspire::InspireHand::CheckSum(length_response.data(), length_response.size());
  fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(length_response));
  inspire::InspireHand length_hand(fake, 1);
  CHECK_TRUE(length_hand.SetPositionRaw(HalfRawPosition()).error == serial::Error::BadLength);
}

void TestInvalidRawPositionDoesNotWrite()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  inspire::InspireHand hand(fake, 1);
  auto raw = HalfRawPosition();
  raw(3) = 1001;
  CHECK_TRUE(hand.SetPositionRaw(raw).error == serial::Error::InvalidArgument);
  CHECK_TRUE(fake->write_api_calls() == 0);
}

void TestInitialReadFailureHasNoValidState()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  auto left = std::make_shared<g1::SerialHandDevice>(fake, 1);
  g1::G1ControlCore core(nullptr, left);
  core.PollState();
  CHECK_TRUE(!core.HasPublishableState());
  for(std::size_t i = g1::kLeftStartIndex; i < g1::kTotalJoints; ++i)
  {
    CHECK_TRUE(!core.state_valid()[i]);
    CHECK_TRUE(core.lost()[i] == 1);
    CHECK_TRUE(core.last_state_error()[i] == serial::Error::Timeout);
  }
}

void TestFailureAfterSuccessRetainsLastValidatedState()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  fake->QueueReadChunk(Bytes(PositionResponse()));
  auto left = std::make_shared<g1::SerialHandDevice>(fake, 1);
  g1::G1ControlCore core(nullptr, left);
  core.PollState();
  CHECK_TRUE(core.HasPublishableState());
  const auto saved = core.qstate();

  fake->QueueWaitTimeout();
  core.PollState();
  CHECK_TRUE(core.HasPublishableState());
  for(std::size_t i = g1::kLeftStartIndex; i < g1::kTotalJoints; ++i)
  {
    CHECK_TRUE(core.state_valid()[i]);
    CHECK_TRUE(Near(core.qstate()[i], saved[i]));
    CHECK_TRUE(core.lost()[i] == 1);
    CHECK_TRUE(core.last_state_error()[i] == serial::Error::Timeout);
  }
}

void TestFakeUsesNoSystemCalls()
{
  serial::FakeSerialTransport fake;
  const uint8_t output = 0x42;
  CHECK_TRUE(serial::WriteAll(fake, &output, 1).ok());
  fake.QueueReadChunk({0x24});
  uint8_t input = 0;
  const auto deadline = serial::ISerialTransport::Clock::now() + std::chrono::milliseconds(1);
  CHECK_TRUE(serial::ReadExact(fake, &input, 1, deadline).ok());
  CHECK_TRUE(input == 0x24);
  CHECK_TRUE(fake.system_call_counts().open == 0);
  CHECK_TRUE(fake.system_call_counts().read == 0);
  CHECK_TRUE(fake.system_call_counts().write == 0);
}

void TestCalibrationStopsAfterFirstReadFailure()
{
  auto fake = std::make_shared<serial::FakeSerialTransport>();
  inspire::InspireHand hand(fake, 1);
  const serial::Result result = hand.Calibration();
  CHECK_TRUE(result.error == serial::Error::Timeout);
  CHECK_TRUE(fake->write_api_calls() == 1);
  CHECK_TRUE(fake->wait_api_calls() == 1);
  CHECK_TRUE(fake->read_api_calls() == 0);
}

} // namespace

int main()
{
  TestCompleteWrite();
  TestMultipleShortWritesThenSuccess();
  TestWriteErrorAfterPartialWrite();
  TestWriteInterruptedThenSuccess();
  TestWriteZeroIsShortWrite();
  TestPositionWriteFailureStopsBeforeRead();
  TestLegacySetPositionRejectsNonFiniteWithoutWrite();
  TestLegacySetPositionPropagatesTransportError();
  TestCompletePositionResponse();
  TestFragmentedPositionResponseUsesOneDeadline();
  TestWaitAndReadInterruptedThenSuccess();
  TestTotalTimeout();
  TestEndOfFile();
  TestWaitAndReadErrorsRemainDistinct();
  TestShortFrame();
  TestBadHeader();
  TestWrongDeviceId();
  TestBadLength();
  TestWrongOpcodeOrAddress();
  TestBadChecksum();
  TestPositionWriteResponseValidation();
  TestInvalidRawPositionDoesNotWrite();
  TestInitialReadFailureHasNoValidState();
  TestFailureAfterSuccessRetainsLastValidatedState();
  TestFakeUsesNoSystemCalls();
  TestCalibrationStopsAfterFirstReadFailure();

  if(failures != 0)
  {
    std::cerr << failures << " serial protocol mock test(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "All serial protocol mock tests passed\n";
  return EXIT_SUCCESS;
}
