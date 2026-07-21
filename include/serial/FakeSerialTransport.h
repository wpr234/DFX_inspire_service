#ifndef SERIAL_FAKE_SERIAL_TRANSPORT_H
#define SERIAL_FAKE_SERIAL_TRANSPORT_H

#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <utility>
#include <vector>

#include "ISerialTransport.h"

namespace serial
{

class FakeSerialTransport final : public ISerialTransport
{
public:
  struct SystemCallCounts
  {
    std::size_t open{0};
    std::size_t read{0};
    std::size_t write{0};
  };

  struct WriteAction
  {
    Error error{Error::Success};
    std::size_t maximum_bytes{std::numeric_limits<std::size_t>::max()};
    int system_error{0};
  };

  struct ReadAction
  {
    Error error{Error::Success};
    int system_error{0};
  };

  void QueueWriteSuccess(std::size_t maximum_bytes = std::numeric_limits<std::size_t>::max())
  {
    write_actions_.push_back({Error::Success, maximum_bytes, 0});
  }

  void QueueWriteInterrupted()
  {
    write_actions_.push_back({Error::Interrupted, 0, EINTR});
  }

  void QueueWriteError(int system_error = EIO)
  {
    write_actions_.push_back({Error::WriteError, 0, system_error});
  }

  void QueueWriteZero()
  {
    write_actions_.push_back({Error::Success, 0, 0});
  }

  void QueueReadChunk(std::vector<uint8_t> bytes)
  {
    read_chunks_.push_back(std::move(bytes));
  }

  void QueueWaitInterrupted()
  {
    wait_actions_.push_back({Error::Interrupted, 0, EINTR});
  }

  void QueueWaitTimeout()
  {
    wait_actions_.push_back({Error::Timeout, 0, 0});
  }

  void QueueWaitError(int system_error = EIO)
  {
    wait_actions_.push_back({Error::WaitError, 0, system_error});
  }

  void QueueReadInterrupted()
  {
    read_actions_.push_back({Error::Interrupted, EINTR});
  }

  void QueueReadError(int system_error = EIO)
  {
    read_actions_.push_back({Error::ReadError, system_error});
  }

  void QueueEndOfFile()
  {
    read_actions_.push_back({Error::EndOfFile, 0});
  }

  void SetStartupError(Error error)
  {
    startup_result_ = {error, 0, 0};
  }

  Result StartupResult() const override { return startup_result_; }

  Result WriteSome(const uint8_t* data, std::size_t length) override
  {
    ++write_api_calls_;
    WriteAction action;
    if(!write_actions_.empty())
    {
      action = write_actions_.front();
      write_actions_.pop_front();
    }

    if(action.error != Error::Success)
    {
      return {action.error, 0, action.system_error};
    }

    const std::size_t count = std::min(length, action.maximum_bytes);
    written_bytes_.insert(written_bytes_.end(), data, data + count);
    return Result::Success(count);
  }

  Result WaitReadable(Deadline deadline) override
  {
    ++wait_api_calls_;
    observed_deadlines_.push_back(deadline);
    if(!wait_actions_.empty())
    {
      const Result action = wait_actions_.front();
      wait_actions_.pop_front();
      return action;
    }
    if(!read_actions_.empty() || !read_chunks_.empty())
    {
      return Result::Success();
    }
    return {Error::Timeout, 0, 0};
  }

  Result ReadSome(uint8_t* data, std::size_t length) override
  {
    ++read_api_calls_;
    if(!read_actions_.empty())
    {
      const ReadAction action = read_actions_.front();
      read_actions_.pop_front();
      if(action.error != Error::Success)
      {
        return {action.error, 0, action.system_error};
      }
    }

    if(read_chunks_.empty())
    {
      return {Error::EndOfFile, 0, 0};
    }

    auto& chunk = read_chunks_.front();
    const std::size_t available = chunk.size() - read_chunk_offset_;
    const std::size_t count = std::min(length, available);
    std::copy_n(chunk.data() + read_chunk_offset_, count, data);
    read_chunk_offset_ += count;
    if(read_chunk_offset_ == chunk.size())
    {
      read_chunks_.pop_front();
      read_chunk_offset_ = 0;
    }
    return Result::Success(count);
  }

  const std::vector<uint8_t>& written_bytes() const { return written_bytes_; }
  std::size_t write_api_calls() const { return write_api_calls_; }
  std::size_t wait_api_calls() const { return wait_api_calls_; }
  std::size_t read_api_calls() const { return read_api_calls_; }
  const SystemCallCounts& system_call_counts() const { return system_call_counts_; }
  const std::vector<Deadline>& observed_deadlines() const { return observed_deadlines_; }

private:
  std::deque<WriteAction> write_actions_;
  std::deque<Result> wait_actions_;
  std::deque<ReadAction> read_actions_;
  std::deque<std::vector<uint8_t>> read_chunks_;
  std::size_t read_chunk_offset_{0};
  std::vector<uint8_t> written_bytes_;
  std::vector<Deadline> observed_deadlines_;
  std::size_t write_api_calls_{0};
  std::size_t wait_api_calls_{0};
  std::size_t read_api_calls_{0};
  SystemCallCounts system_call_counts_{};
  Result startup_result_{Result::Success()};
};

} // namespace serial

#endif // SERIAL_FAKE_SERIAL_TRANSPORT_H
