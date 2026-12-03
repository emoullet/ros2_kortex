#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

#include "kortex_driver/hardware_interface.hpp"
#include "velocity_mode.hpp"

namespace
{
namespace api = Kinova::Api;
using kortex_driver::VelocityMode;
using namespace std::chrono_literals;

TEST(KortexVelocityHardware, AcceptsInternalGripperFlagFromXacro)
{
  hardware_interface::HardwareComponentInterfaceParams params;
  auto & info = params.hardware_info;
  info.name = "KortexMultiInterfaceHardware";
  info.hardware_parameters = {
    {"arm_command_mode", "velocity"},
    {"robot_ip", "127.0.0.1"},
    {"username", "test"},
    {"password", "test"},
    {"port", "10000"},
    {"port_realtime", "10001"},
    {"cyclic_udp_timeout_ms", "2"},
    {"qontrol_result_timeout_ms", "125"},
    {"session_inactivity_timeout_ms", "60000"},
    {"connection_inactivity_timeout_ms", "2000"},
    {"use_internal_bus_gripper_comm", "True"},
    {"gripper_joint_name", "robotiq_85_left_knuckle_joint"},
    {"gripper_max_velocity", "100.0"},
    {"gripper_max_force", "100.0"},
    {"joint_velocity_limits_rad_s", "0.05,0.05,0.05,0.05,0.05,0.05,0.05"},
  };
  for (int i = 1; i <= 7; ++i) {
    hardware_interface::ComponentInfo joint;
    joint.name = "joint_" + std::to_string(i);
    auto & limit = info.limits[joint.name];
    limit.has_velocity_limits = true;
    limit.max_velocity = 1.0;
    joint.command_interfaces.emplace_back().name = "velocity";
    info.joints.push_back(joint);
  }
  auto & gripper = info.joints.emplace_back();
  gripper.name = "robotiq_85_left_knuckle_joint";
  gripper.command_interfaces.emplace_back().name = "position";
  info.limits[gripper.name];

  kortex_driver::KortexMultiInterfaceHardware driver;
  ASSERT_EQ(driver.on_init(params), CallbackReturn::SUCCESS);
  const auto interfaces = driver.export_command_interfaces();
  ASSERT_EQ(interfaces.size(), 9U);
  EXPECT_EQ(interfaces.front().get_name(), "robotiq_85_left_knuckle_joint/position");
  EXPECT_EQ(interfaces.back().get_name(), "kinova_velocity/result_sequence");
}

class VelocityModeTest : public testing::Test
{
protected:
  void SetUp() override
  {
    for (std::size_t i = 0; i < VelocityMode::axes; ++i) {
      modes[i] = api::ActuatorConfig::POSITION;
      changes[i] = 0;
      reads[i] = 0;
    }
    VelocityMode::Link link;
    link.feedback = [this] { return sample(); };
    link.refresh = [this](const VelocityMode::Command & command) {
      frames.push_back(command);
      if (udp_error) {
        throw std::runtime_error("UDP timeout");
      }
      return sample();
    };
    link.enter_low_level = [this] { low_level = true; };
    link.set_mode = [this](unsigned int id, VelocityMode::Mode value) {
      ++changes.at(id - 1);
      if (value == api::ActuatorConfig::POSITION && bad_axis == id) {
        throw std::runtime_error("SetControlMode failed");
      }
      modes.at(id - 1) = value;
    };
    link.get_mode = [this](unsigned int id) {
      ++reads.at(id - 1);
      if (block_readback && id == 7) {
        const auto limit = std::chrono::steady_clock::now() + 250ms;
        while (block_readback && std::chrono::steady_clock::now() < limit) {
          std::this_thread::sleep_for(1ms);
        }
      }
      return modes.at(id - 1).load();
    };
    std::array<VelocityMode::JointLimit, VelocityMode::axes> limits;
    limits.fill({0.05, -2.0, 2.0});
    driver = std::make_unique<VelocityMode>(
      std::move(link), limits, 125ms, true, rclcpp::get_logger("test_velocity"));
    driver->begin();
    ASSERT_TRUE(pump([this] { return driver->waiting(); }));
  }

  VelocityMode::Feedback sample() const
  {
    VelocityMode::Feedback feedback;
    feedback.mutable_base()->set_active_state(low_level && !incompatible ?
      api::Common::ARMSTATE_SERVOING_LOW_LEVEL : api::Common::ARMSTATE_SERVOING_READY);
    for (std::size_t i = 0; i < VelocityMode::axes; ++i) {
      auto * axis = feedback.add_actuators();
      axis->set_position(position + static_cast<float>(i));
      if (malformed && i == 6) {
        axis->set_velocity(std::numeric_limits<float>::quiet_NaN());
      }
    }
    feedback.mutable_interconnect()->mutable_gripper_feedback()->add_motor()->set_position(25.0F);
    return feedback;
  }

  void tick(std::chrono::milliseconds elapsed = 1ms)
  {
    time += elapsed;
    driver->tick(time, 0.001, speeds, sequence, 0.405, 100.0, 100.0);
  }

  template<typename Predicate>
  bool pump(Predicate done)
  {
    for (int i = 0; i < 80 && !done(); ++i) {
      tick();
      std::this_thread::sleep_for(1ms);
    }
    return done();
  }

  void enterVelocity()
  {
    ASSERT_TRUE(driver->startVelocity());
    ASSERT_TRUE(pump([this] { return driver->ready(); }));
    ++sequence;
    tick();
  }

  std::atomic<bool> low_level{false};
  std::atomic<unsigned int> bad_axis{0};
  std::atomic<bool> block_readback{false};
  std::array<std::atomic<VelocityMode::Mode>, 7> modes;
  std::array<std::atomic<unsigned int>, 7> reads;
  std::array<std::atomic<unsigned int>, 7> changes;
  bool incompatible = false;
  bool malformed = false;
  bool udp_error = false;
  float position = 12.0F;
  double sequence = 0;
  VelocityMode::Clock::time_point time{};
  std::vector<double> speeds = std::vector<double>(7, 0.0);
  std::vector<VelocityMode::Command> frames;
  std::unique_ptr<VelocityMode> driver;
};

TEST_F(VelocityModeTest, CyclesWhileTcpReadbackIsPending)
{
  block_readback = true;
  ASSERT_TRUE(driver->startVelocity());
  ASSERT_TRUE(pump([this] { return reads[6] >= 2U; }));
  const auto count = frames.size();
  for (int i = 0; i < 5; ++i) {
    tick();
  }
  EXPECT_EQ(frames.size(), count + 5);
  EXPECT_FALSE(driver->ready());
  for (int i = 0; i < 7; ++i) {
    EXPECT_FLOAT_EQ(frames.back().actuators(i).velocity(), 0.0F);
    EXPECT_FLOAT_EQ(frames.back().actuators(i).position(), 12.0F + i);
  }
  block_readback = false;
  ASSERT_TRUE(pump([this] { return driver->ready(); }));
  for (std::size_t i = 0; i < VelocityMode::axes; ++i) {
    EXPECT_EQ(modes[i].load(), api::ActuatorConfig::VELOCITY);
    EXPECT_EQ(changes[i].load(), 2U);
    EXPECT_EQ(reads[i].load(), 2U);
  }
}

TEST_F(VelocityModeTest, SameSpeedRemainsFreshUntilSequenceStops)
{
  ASSERT_NO_FATAL_FAILURE(enterVelocity());
  speeds.assign(7, 0.025);
  for (int i = 0; i < 10; ++i) {
    ++sequence;
    position += 0.1F;
    tick(25ms);
    EXPECT_TRUE(driver->ready());
    EXPECT_NEAR(frames.back().actuators(6).velocity(), 0.025 * 180.0 / std::acos(-1.0), 1e-6);
    EXPECT_NEAR(frames.back().actuators(0).position(), position - 0.1F, 1e-5);
    EXPECT_FLOAT_EQ(frames.back().interconnect().gripper_command().motor_cmd(0).position(), 50.0F);
  }

  tick(125ms);
  ASSERT_TRUE(driver->locked());
  ASSERT_TRUE(pump([this] { return driver->holding(); }));
  ++sequence;
  tick();
  EXPECT_FALSE(driver->startVelocity());
  EXPECT_FLOAT_EQ(frames.back().actuators(6).velocity(), 0.0F);
}

TEST_F(VelocityModeTest, RecoversFromUdpAndInvalidFeedbackWithFixedPose)
{
  ASSERT_NO_FATAL_FAILURE(enterVelocity());
  udp_error = true;
  tick();
  ASSERT_TRUE(driver->locked());
  EXPECT_FALSE(driver->holding());

  udp_error = false;
  malformed = true;
  tick();
  EXPECT_FALSE(driver->holding());
  malformed = false;
  incompatible = true;
  tick();
  EXPECT_FALSE(driver->holding());

  incompatible = false;
  position = 22.0F;
  tick();
  tick();
  position = 23.0F;
  ASSERT_TRUE(pump([this] { return driver->holding(); }));
  tick();
  for (int i = 0; i < 7; ++i) {
    EXPECT_FLOAT_EQ(frames.back().actuators(i).position(), 22.0F + i);
    EXPECT_FLOAT_EQ(frames.back().actuators(i).velocity(), 0.0F);
    EXPECT_EQ(modes[static_cast<std::size_t>(i)].load(), api::ActuatorConfig::POSITION);
  }
}

TEST_F(VelocityModeTest, AttemptsAllSevenAxesWhenPositionSwitchFails)
{
  ASSERT_NO_FATAL_FAILURE(enterVelocity());
  bad_axis = 3;
  driver->requestHold("Deactivate");
  ASSERT_TRUE(pump([this] { return reads[6].load() == 3U; }));
  EXPECT_TRUE(driver->locked());
  EXPECT_FALSE(driver->holding());
  EXPECT_EQ(modes[6].load(), api::ActuatorConfig::POSITION);
  EXPECT_EQ(modes[2].load(), api::ActuatorConfig::VELOCITY);
  tick();
  bad_axis = 0;
  tick(251ms);
  ASSERT_TRUE(pump([this] { return driver->holding(); }));
  EXPECT_EQ(modes[2].load(), api::ActuatorConfig::POSITION);
  EXPECT_FALSE(driver->startVelocity());
}

TEST_F(VelocityModeTest, GuardsBoundedAxesFromMeasuredPosition)
{
  ASSERT_NO_FATAL_FAILURE(enterVelocity());
  position = 120.0F;
  ++sequence;
  speeds.assign(7, 0.05);
  tick();
  tick();
  EXPECT_FLOAT_EQ(frames.back().actuators(0).velocity(), 0.0F);

  ++sequence;
  speeds.assign(7, -0.02);
  tick();
  EXPECT_LT(frames.back().actuators(0).velocity(), 0.0F);
}
}  // namespace
