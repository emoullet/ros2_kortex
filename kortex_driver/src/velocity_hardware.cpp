#include "kortex_driver/hardware_interface.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "ActuatorConfigClientRpc.h"
#include "velocity_mode.hpp"

namespace kortex_driver
{
namespace
{
using namespace std::chrono_literals;
const auto LOGGER = rclcpp::get_logger("KortexMultiInterfaceHardware");
constexpr char sequence_interface[] = "kinova_velocity/result_sequence";
constexpr k_api::RouterClientSendOptions tcp_options{false, 0, 100};

bool contains(const std::vector<std::string> & names, const std::string & name)
{
  return std::find(names.begin(), names.end(), name) != names.end();
}
}  // namespace

KortexMultiInterfaceHardware::~KortexMultiInterfaceHardware()
{
  if (velocity_mode_) {
    stopVelocity();
  }
}

CallbackReturn KortexMultiInterfaceHardware::configureVelocity()
{
  try {
    const auto & params = info_.hardware_parameters;
    const auto read_integer = [&params](const char * name, int maximum) {
      std::size_t end = 0;
      const auto & text = params.at(name);
      const auto value = std::stoi(text, &end);
      if (end != text.size() || value <= 0 || value > maximum) {
        throw std::invalid_argument(name);
      }
      return value;
    };

    if (params.at("robot_ip").empty() || params.at("username").empty() ||
      params.at("password").empty())
    {
      throw std::invalid_argument("Incomplete Kortex connection parameters");
    }
    velocity_tcp_port_ = read_integer("port", 65535);
    velocity_udp_port_ = read_integer("port_realtime", 65535);
    velocity_udp_timeout_ms_ = read_integer("cyclic_udp_timeout_ms", 1000);
    velocity_result_timeout_ = std::chrono::milliseconds(
      read_integer("qontrol_result_timeout_ms", 60000));
    velocity_session_info_.set_username(params.at("username"));
    velocity_session_info_.set_password(params.at("password"));
    velocity_session_info_.set_session_inactivity_timeout(
      read_integer("session_inactivity_timeout_ms", 3600000));
    velocity_session_info_.set_connection_inactivity_timeout(
      read_integer("connection_inactivity_timeout_ms", 3600000));

    gripper_joint_name_ = params.at("gripper_joint_name");
    gripper_speed_command_ = std::stod(params.at("gripper_max_velocity"));
    gripper_force_command_ = std::stod(params.at("gripper_max_force"));
    if (!std::isfinite(gripper_speed_command_) || !std::isfinite(gripper_force_command_) ||
      gripper_speed_command_ < 0.0 || gripper_speed_command_ > 100.0 ||
      gripper_force_command_ < 0.0 || gripper_force_command_ > 100.0)
    {
      throw std::invalid_argument("Invalid gripper speed or force");
    }

    auto per_axis = params.at("joint_velocity_limits_rad_s");
    std::replace(per_axis.begin(), per_axis.end(), ',', ' ');
    std::istringstream input(per_axis);
    for (auto & speed : velocity_limits_) {
      if (!(input >> speed) || !std::isfinite(speed) || speed <= 0.0) {
        throw std::invalid_argument("Expected seven positive velocity limits");
      }
    }
    if (!(input >> std::ws).eof()) {
      throw std::invalid_argument("Expected exactly seven velocity limits");
    }

    unsigned int grippers = 0;
    for (const auto & joint : info_.joints) {
      if (use_internal_bus_gripper_comm_ && joint.name == gripper_joint_name_) {
        ++grippers;
        continue;
      }
      const auto & limit = info_.limits.at(joint.name);
      if (joint.command_interfaces.size() != 1 || joint.command_interfaces[0].name != "velocity" ||
        !limit.has_velocity_limits || !std::isfinite(limit.max_velocity) ||
        limit.max_velocity <= 0.0 ||
        (limit.has_position_limits && (!std::isfinite(limit.min_position) ||
        !std::isfinite(limit.max_position) || limit.min_position >= limit.max_position)))
      {
        throw std::invalid_argument("Invalid velocity interface or URDF limits for " + joint.name);
      }
      velocity_joint_interfaces_.push_back(joint.name + "/velocity");
    }
    if (velocity_joint_interfaces_.size() != VelocityMode::axes ||
      grippers != (use_internal_bus_gripper_comm_ ? 1U : 0U))
    {
      throw std::invalid_argument("Kinova velocity profile requires seven arm joints");
    }

    actuator_count_ = VelocityMode::axes;
    arm_positions_.resize(actuator_count_, NO_CMD);
    arm_velocities_.resize(actuator_count_, NO_CMD);
    arm_efforts_.resize(actuator_count_, NO_CMD);
    arm_commands_velocities_.resize(actuator_count_, 0.0);
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(LOGGER, "Invalid Kinova velocity configuration: %s", e.what());
    return CallbackReturn::ERROR;
  }
}

CallbackReturn KortexMultiInterfaceHardware::activateVelocity()
{
  try {
    velocity_ready_ = 0.0;
    velocity_sequence_ = NO_CMD;
    gripper_command_position_ = NO_CMD;
    gripper_controller_running_ = false;
    std::fill(arm_commands_velocities_.begin(), arm_commands_velocities_.end(), 0.0);

    const auto & ip = info_.hardware_parameters.at("robot_ip");
    router_tcp_.SetActivationStatus(true);
    router_udp_realtime_.SetActivationStatus(true);
    if (!transport_tcp_.connect(ip, velocity_tcp_port_) ||
      !transport_udp_realtime_.connect(ip, velocity_udp_port_))
    {
      throw std::runtime_error("Cannot connect Kortex TCP and UDP transports");
    }
    session_manager_.CreateSession(velocity_session_info_);
    velocity_tcp_session_open_ = true;
    if (base_.GetActuatorCount(0, tcp_options).count() != VelocityMode::axes) {
      throw std::runtime_error("Robot did not report seven actuators");
    }
    session_manager_real_time_.CreateSession(velocity_session_info_);
    velocity_udp_session_open_ = true;

    VelocityMode::Link link;
    const k_api::RouterClientSendOptions udp_options{false, 0,
      static_cast<uint32_t>(velocity_udp_timeout_ms_)};
    link.feedback = [this, udp_options] { return base_cyclic_.RefreshFeedback(0, udp_options); };
    link.refresh = [this, udp_options](const auto & command) {
      return base_cyclic_.Refresh(command, 0, udp_options);
    };
    link.enter_low_level = [this] {
      k_api::Base::ServoingModeInformation mode;
      mode.set_servoing_mode(k_api::Base::LOW_LEVEL_SERVOING);
      base_.SetServoingMode(mode, 0, tcp_options);
      if (base_.GetServoingMode(0, tcp_options).servoing_mode() != mode.servoing_mode()) {
        throw std::runtime_error("LOW_LEVEL_SERVOING was not confirmed");
      }
    };
    auto actuator_config = std::make_shared<k_api::ActuatorConfig::ActuatorConfigClient>(
      &router_tcp_);
    link.set_mode = [actuator_config](unsigned int id, auto mode) {
      k_api::ActuatorConfig::ControlModeInformation request;
      request.set_control_mode(mode);
      actuator_config->SetControlMode(request, id, tcp_options);
    };
    link.get_mode = [actuator_config](unsigned int id) {
      return actuator_config->GetControlMode(id, tcp_options).control_mode();
    };

    std::array<VelocityMode::JointLimit, VelocityMode::axes> limits;
    for (std::size_t i = 0; i < limits.size(); ++i) {
      const auto & name = velocity_joint_interfaces_[i];
      const auto & limit = info_.limits.at(name.substr(0, name.find('/')));
      const auto infinity = std::numeric_limits<double>::infinity();
      limits[i] = {std::min(velocity_limits_[i], limit.max_velocity),
        limit.has_position_limits ? limit.min_position : -infinity,
        limit.has_position_limits ? limit.max_position : infinity};
    }
    velocity_mode_ = std::make_unique<VelocityMode>(
      std::move(link), limits, velocity_result_timeout_, use_internal_bus_gripper_comm_, LOGGER);
    velocity_mode_->begin();

    const auto deadline = VelocityMode::Clock::now() + 2s;
    while (!velocity_mode_->waiting() && !velocity_mode_->locked() &&
      VelocityMode::Clock::now() < deadline)
    {
      const auto now = VelocityMode::Clock::now();
      writeVelocity(0.001);
      std::this_thread::sleep_until(now + 1ms);
    }
    if (!velocity_mode_->waiting()) {
      throw std::runtime_error("Initial POSITION hold was not confirmed");
    }
    read(rclcpp::Time{}, rclcpp::Duration{0, 0});
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(LOGGER, "Kinova velocity activation failed: %s", e.what());
    stopVelocity();
    return CallbackReturn::ERROR;
  }
}

return_type KortexMultiInterfaceHardware::checkVelocitySwitch(
  const std::vector<std::string> & start, const std::vector<std::string> & stop) const
{
  const auto count_arm = [this](const std::vector<std::string> & interfaces) {
    return std::count_if(
      velocity_joint_interfaces_.begin(), velocity_joint_interfaces_.end(),
      [&interfaces](const auto & name) { return contains(interfaces, name); });
  };
  const auto starting = count_arm(start);
  const auto stopping = count_arm(stop);
  const auto complete = [](auto count, const auto & interfaces) {
    return count == static_cast<decltype(count)>(VelocityMode::axes) &&
      contains(interfaces, sequence_interface);
  };
  if ((starting != 0 || contains(start, sequence_interface)) &&
    (!complete(starting, start) || stopping != 0 || !velocity_mode_ || !velocity_mode_->waiting()))
  {
    RCLCPP_ERROR(LOGGER, "Kinova velocity requires seven joint interfaces, a counter and a fresh profile");
    return return_type::ERROR;
  }
  if ((stopping != 0 || contains(stop, sequence_interface)) && !complete(stopping, stop)) {
    return return_type::ERROR;
  }
  return return_type::OK;
}

return_type KortexMultiInterfaceHardware::switchVelocity(
  const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  if (contains(stop, sequence_interface) && velocity_mode_ && !velocity_mode_->holding()) {
    velocity_mode_->requestHold("Qontrol controller stopped");
  }
  if (contains(start, sequence_interface) && (!velocity_mode_ || !velocity_mode_->startVelocity())) {
    return return_type::ERROR;
  }
  const auto gripper_interface = gripper_joint_name_ + "/position";
  if (contains(stop, gripper_interface)) {
    gripper_controller_running_ = false;
  }
  if (contains(start, gripper_interface)) {
    gripper_command_position_ = gripper_position_;
    gripper_controller_running_ = true;
  }
  return return_type::OK;
}

return_type KortexMultiInterfaceHardware::writeVelocity(double period)
{
  if (velocity_mode_) {
    velocity_mode_->tick(
      VelocityMode::Clock::now(), period, arm_commands_velocities_, velocity_sequence_,
      gripper_controller_running_ ? gripper_command_position_ : NO_CMD,
      gripper_speed_command_, gripper_force_command_);
  }
  return return_type::OK;
}

CallbackReturn KortexMultiInterfaceHardware::stopVelocity()
{
  bool confirmed = true;
  if (velocity_mode_) {
    if (!velocity_mode_->holding() &&
      velocity_mode_->feedback().actuators_size() == static_cast<int>(VelocityMode::axes))
    {
      velocity_mode_->requestHold("Kinova velocity profile stopping");
      const auto deadline = VelocityMode::Clock::now() + 2s;
      auto now = VelocityMode::Clock::now();
      while (!velocity_mode_->holding() && (now < deadline || velocity_mode_->transitionPending())) {
        velocity_mode_->tick(
          now, 0.001, arm_commands_velocities_, velocity_sequence_,
          NO_CMD, gripper_speed_command_, gripper_force_command_, now < deadline);
        std::this_thread::sleep_until(now + 1ms);
        now = VelocityMode::Clock::now();
      }
    }
    confirmed = velocity_mode_->holding() || velocity_mode_->waiting();
    velocity_mode_.reset();
  }
  velocity_ready_ = 0.0;
  if (!confirmed) {
    RCLCPP_ERROR(LOGGER, "Closing Kortex sessions with POSITION hold unconfirmed");
  }
  closeVelocitySessions();
  return confirmed ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

void KortexMultiInterfaceHardware::closeVelocitySessions()
{
  const auto close = [](auto & session, bool & open) {
    if (open) {
      try {
        session.CloseSession();
      } catch (const std::exception & e) {
        RCLCPP_WARN(LOGGER, "Kortex session close failed: %s", e.what());
      }
      open = false;
    }
  };
  close(session_manager_real_time_, velocity_udp_session_open_);
  close(session_manager_, velocity_tcp_session_open_);
  router_udp_realtime_.SetActivationStatus(false);
  transport_udp_realtime_.disconnect();
  router_tcp_.SetActivationStatus(false);
  transport_tcp_.disconnect();
}

CallbackReturn KortexMultiInterfaceHardware::on_shutdown(const rclcpp_lifecycle::State &)
{
  return velocity_profile_ && velocity_mode_ ? stopVelocity() : CallbackReturn::SUCCESS;
}
}  // namespace kortex_driver
