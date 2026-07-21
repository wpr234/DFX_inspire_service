#include "inspire.h"
#include "param.h"

#include "dds/Publisher.h"
#include "dds/Subscription.h"
#include <unitree/idl/go2/MotorCmds_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/common/thread/recurrent_thread.hpp>

#include <array>
#include <cstdint>
#include <stdexcept>

class InspireRunner
{
public:
  InspireRunner()
  {
    serial = std::make_shared<SerialPort>(param::serial_port, B115200);
    const ::serial::Result startup_result = serial->StartupResult();
    if(!startup_result.ok())
    {
      throw std::runtime_error("Failed to initialize H1 Inspire serial port");
    }

    // inspire
    righthand = std::make_shared<inspire::InspireHand>(serial, 1); // ID 1
    lefthand = std::make_shared<inspire::InspireHand>(serial, 2); // ID 2

    // dds
    handcmd = std::make_shared<unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_>>(
        "rt/" + param::ns + "/cmd");
    handstate = std::make_unique<unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>>(
        "rt/" + param::ns + "/state");
    handstate->lock();
    handstate->msg_.states().resize(12);
    handstate->unlock();

    // Start running
    thread = std::make_shared<unitree::common::RecurrentThread>(
      10000, std::bind(&InspireRunner::run, this)
    );
  }

  ~InspireRunner()
  {
    thread.reset();
  }

  void run()
  {
    // Set command
    unitree_go::msg::dds_::MotorCmds_ command_message;
    if(handcmd->getLatest(command_message))
    {
      if(command_message.cmds().size() < 12)
      {
        last_right_command_error = ::serial::Error::InvalidArgument;
        last_left_command_error = ::serial::Error::InvalidArgument;
        ++right_command_error_count;
        ++left_command_error_count;
      }
      else
      {
        for(int i(0); i<12; i++)
        {
          qcmd(i) = command_message.cmds()[i].q();
        }
        const int16_t right_result = righthand->SetPosition(qcmd.block<6, 1>(0, 0));
        last_right_command_error = static_cast<::serial::Error>(right_result);
        if(right_result != 0)
        {
          ++right_command_error_count;
        }
        const int16_t left_result = lefthand->SetPosition(qcmd.block<6, 1>(6, 0));
        last_left_command_error = static_cast<::serial::Error>(left_result);
        if(left_result != 0)
        {
          ++left_command_error_count;
        }
      }
    }

    // Recv state
    Eigen::Matrix<double, 6, 1> qtemp{Eigen::Matrix<double, 6, 1>::Zero()};
    if(righthand->GetPosition(qtemp) == 0)
    {
      qstate.block<6, 1>(0, 0) = qtemp;
      right_state_valid = true;
    }
    else
    {
      for(int i(0); i<6; i++)
      {
        ++lost[static_cast<std::size_t>(i)];
      }
      // spdlog::debug("Failed to get right hand state");
    }
    if(lefthand->GetPosition(qtemp) == 0)
    {
      qstate.block<6, 1>(6, 0) = qtemp;
      left_state_valid = true;
    }
    else
    {
      for(int i(0); i<6; i++)
      {
        ++lost[static_cast<std::size_t>(i + 6)];
      }
      // spdlog::debug("Failed to get left hand state");
    }
    if(!right_state_valid || !left_state_valid)
    {
      return;
    }
    if(handstate->trylock())
    {
        for(int i(0); i<12; i++)
        {
            handstate->msg_.states()[i].q() = qstate(i);
            handstate->msg_.states()[i].lost() = lost[static_cast<std::size_t>(i)];
        }
        handstate->unlockAndPublish();
    }
  }

  // inspire
  SerialPort::SharedPtr serial;
  std::shared_ptr<inspire::InspireHand> lefthand;
  std::shared_ptr<inspire::InspireHand> righthand;
  Eigen::Matrix<double, 12, 1> qcmd{Eigen::Matrix<double, 12, 1>::Zero()};
  Eigen::Matrix<double, 12, 1> qstate{Eigen::Matrix<double, 12, 1>::Zero()};
  bool right_state_valid{false};
  bool left_state_valid{false};
  std::array<uint32_t, 12> lost{};
  ::serial::Error last_right_command_error{::serial::Error::Success};
  ::serial::Error last_left_command_error{::serial::Error::Success};
  uint64_t right_command_error_count{0};
  uint64_t left_command_error_count{0};

  // dds
  std::unique_ptr<unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>> handstate;
  std::shared_ptr<unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_>> handcmd;

  // Declared last so it is destroyed first, before every dependency above.
  unitree::common::ThreadPtr thread;
};

int main(int argc, char ** argv)
{
  auto vm = param::helper(argc, argv);
  unitree::robot::ChannelFactory::Instance()->Init(0, param::network);

  std::cout << " --- Unitree Robotics --- " << std::endl;
  std::cout << "  Inspire Hand Controller  " << std::endl;

  InspireRunner runner;
 
  while (true)
  {
    sleep(1);
  }
  return 0;
}
