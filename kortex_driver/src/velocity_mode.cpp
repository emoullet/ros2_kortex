#include "velocity_mode.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "ActuatorCyclic.pb.h"
#include "kortex_driver/kortex_math_util.hpp"
#include "rclcpp/logging.hpp"

namespace kortex_driver
{
namespace
{
namespace api = Kinova::Api;
using namespace std::chrono_literals;

bool faultFree(const VelocityMode::Feedback & sample)
{
  const auto & base = sample.base();
  return base.active_state() != api::Common::ARMSTATE_IN_FAULT &&
    base.fault_bank_a() == 0 && base.fault_bank_b() == 0 &&
    std::all_of(sample.actuators().begin(), sample.actuators().end(), [](const auto & axis) {
      return axis.fault_bank_a() == 0 && axis.fault_bank_b() == 0;
    });
}
}  // namespace

VelocityMode::VelocityMode(
  Link link, std::array<JointLimit, axes> limits, std::chrono::milliseconds result_timeout,
  bool has_gripper, rclcpp::Logger logger)
: link_(std::move(link)), limits_(limits), result_timeout_(result_timeout),
  has_gripper_(has_gripper), logger_(std::move(logger))
{
  for (std::size_t i = 0; i < axes; ++i) {
    frame_.add_actuators()->set_flags(api::ActuatorCyclic::SERVO_ENABLE);
  }
  if (has_gripper_) {
    frame_.mutable_interconnect()->mutable_gripper_command()->add_motor_cmd();
  }
}

VelocityMode::~VelocityMode()
{
  finishModeRequests();
}

void VelocityMode::finishModeRequests()
{
  locked_.store(true);
  if (mode_request_.valid()) {
    mode_request_.wait();
  }
}

void VelocityMode::begin()
{
  auto sample = link_.feedback();
  if (!valid(sample) || !faultFree(sample)) {
    throw std::runtime_error("Invalid initial Kinova feedback or existing fault");
  }
  feedback_ = std::move(sample);
  capturePose();
  setMode(api::ActuatorConfig::POSITION, true);
}

bool VelocityMode::waiting() const { return phase_ == Phase::position; }
bool VelocityMode::ready() const { return phase_ == Phase::velocity; }
bool VelocityMode::holding() const { return phase_ == Phase::held; }

bool VelocityMode::startVelocity()
{
  if (!waiting() || locked()) {
    return false;
  }
  capturePose();
  phase_ = Phase::arming;
  verified_ = false;
  return true;
}

void VelocityMode::requestHold(const char * reason)
{
  if (phase_ == Phase::stopping) {
    return;
  }
  const bool was_held = holding();
  locked_.store(true);
  phase_ = Phase::stopping;
  verified_ = false;
  pose_captured_ = was_held;
  next_retry_ = {};
  RCLCPP_WARN(logger_, "%s. POSITION hold not confirmed", reason);
}

void VelocityMode::setMode(Mode mode, bool enter_low_level)
{
  requested_phase_ = phase_;
  mode_request_ = std::async(std::launch::async, [this, mode, enter_low_level] {
    if (enter_low_level) {
      link_.enter_low_level();
      low_level_confirmed_.store(true);
    }
    std::exception_ptr failure;
    for (unsigned int id = 1; id <= axes; ++id) {
      if (mode == api::ActuatorConfig::VELOCITY && locked()) {
        throw std::runtime_error("VELOCITY transition interrupted");
      }
      try {
        link_.set_mode(id, mode);
      } catch (const std::exception &) {
        if (mode == api::ActuatorConfig::VELOCITY) {
          throw;
        }
        // Restore the other axes even if an individual actuator is unreachable.
        if (!failure) {
          failure = std::current_exception();
        }
      }
    }
    for (unsigned int id = 1; id <= axes; ++id) {
      try {
        if (link_.get_mode(id) != mode) {
          throw std::runtime_error("Actuator " + std::to_string(id) + " mode was not confirmed");
        }
      } catch (const std::exception &) {
        if (!failure) {
          failure = std::current_exception();
        }
      }
    }
    if (failure) {
      std::rethrow_exception(failure);
    }
  });
}

bool VelocityMode::valid(const Feedback & sample) const
{
  if (sample.actuators_size() != static_cast<int>(axes) || !sample.has_base()) {
    return false;
  }
  if (has_gripper_) {
    const auto & grip = sample.interconnect().gripper_feedback();
    if (grip.motor_size() != 1 || !std::isfinite(grip.motor(0).position()) ||
      !std::isfinite(grip.motor(0).velocity()))
    {
      return false;
    }
  }
  return std::all_of(sample.actuators().begin(), sample.actuators().end(), [](const auto & axis) {
    return std::isfinite(axis.position()) && std::isfinite(axis.velocity()) &&
      std::isfinite(axis.torque());
  });
}

bool VelocityMode::compatible() const
{
  return feedback_.base().active_state() == api::Common::ARMSTATE_SERVOING_LOW_LEVEL &&
    faultFree(feedback_);
}

void VelocityMode::capturePose()
{
  for (std::size_t i = 0; i < axes; ++i) {
    position_hold_[i] = feedback_.actuators(static_cast<int>(i)).position();
  }
  if (has_gripper_) {
    gripper_hold_ = feedback_.interconnect().gripper_feedback().motor(0).position();
  }
}

bool VelocityMode::checkResult(
  Clock::time_point now, const std::vector<double> & speeds, double sequence)
{
  if (now - last_result_ >= result_timeout_) {
    requestHold("Qontrol results expired");
    return false;
  }
  if (sequence == sequence_ || (!seen_result_ && std::isnan(sequence))) {
    return seen_result_;
  }
  if (!std::isfinite(sequence) || sequence < 0.0 || sequence > 4294967295.0 || sequence != std::trunc(sequence) ||
    speeds.size() != axes ||
    !std::all_of(speeds.begin(), speeds.end(), [this](double speed) {
      return std::isfinite(speed) && (seen_result_ || speed == 0.0);
    }))
  {
    requestHold("Invalid Qontrol velocity result");
    return false;
  }
  sequence_ = sequence;
  last_result_ = now;
  seen_result_ = true;
  return true;
}

void VelocityMode::populateFrame(
  bool move, double period, const std::vector<double> & speeds, double gripper_position,
  double gripper_speed, double gripper_force)
{
  frame_.set_frame_id((frame_.frame_id() + 1U) & 0xffffU);
  for (std::size_t i = 0; i < axes; ++i) {
    const auto index = static_cast<int>(i);
    auto * axis = frame_.mutable_actuators(index);
    const auto measured = feedback_.actuators(index).position();
    axis->set_position(ready() || (phase_ == Phase::stopping && !pose_captured_) ?
      measured : position_hold_[i]);
    double speed = 0.0;
    if (move) {
      const auto q = KortexMathUtil::wrapRadiansFromMinusPiToPi(KortexMathUtil::toRad(measured));
      const auto & limit = limits_[i];
      const auto low = std::clamp((limit.lower - q) / period, -limit.speed, 0.0);
      const auto high = std::clamp((limit.upper - q) / period, 0.0, limit.speed);
      speed = std::clamp(speeds[i], low, high);
    }
    axis->set_velocity(static_cast<float>(KortexMathUtil::toDeg(speed)));
    axis->set_command_id(frame_.frame_id());
  }
  if (has_gripper_) {
    auto * interconnect = frame_.mutable_interconnect();
    interconnect->mutable_command_id()->set_identifier(frame_.frame_id());
    interconnect->mutable_gripper_command()->mutable_command_id()->set_identifier(frame_.frame_id());
    auto * motor = interconnect->mutable_gripper_command()->mutable_motor_cmd(0);
    const bool command_gripper = !locked() && std::isfinite(gripper_position);
    motor->set_position(command_gripper ?
      static_cast<float>(std::clamp(gripper_position / 0.81 * 100.0, 0.0, 100.0)) : gripper_hold_);
    motor->set_velocity(command_gripper ? static_cast<float>(gripper_speed) : 0.0F);
    motor->set_force(static_cast<float>(gripper_force));
  }
}

void VelocityMode::tick(
  Clock::time_point now, double period, const std::vector<double> & speeds, double sequence,
  double gripper_position, double gripper_speed, double gripper_force, bool allow_transition)
{
  if (mode_request_.valid() && mode_request_.wait_for(0ms) == std::future_status::ready) {
    try {
      mode_request_.get();
      verified_ = requested_phase_ == phase_;
    } catch (const std::exception & e) {
      if (phase_ == Phase::stopping) {
        next_retry_ = now + 250ms;
        RCLCPP_WARN(logger_, "POSITION hold not confirmed: %s", e.what());
      } else {
        requestHold(e.what());
      }
    }
  }

  bool move = ready() && checkResult(now, speeds, sequence);
  if (move && (!std::isfinite(period) || period <= 0.0 || speeds.size() != axes ||
    !std::all_of(speeds.begin(), speeds.end(), [](double v) { return std::isfinite(v); })))
  {
    requestHold("Invalid cyclic velocity or control period");
    move = false;
  }

  try {
    // Some firmware only reports low-level active after the first command frame.
    const bool cyclic = compatible() ||
      (phase_ == Phase::starting && low_level_confirmed_.load() && faultFree(feedback_));
    if (cyclic) {
      populateFrame(move, period, speeds, gripper_position, gripper_speed, gripper_force);
    }
    auto sample = cyclic ? link_.refresh(frame_) : link_.feedback();
    if (!valid(sample)) {
      requestHold("Invalid Kortex UDP feedback");
      return;
    }
    feedback_ = std::move(sample);
    if (!compatible()) {
      if (phase_ != Phase::starting) {
        requestHold("Kortex feedback reports an incompatible arm state");
      }
      return;
    }
    // A compatible feedback-only response allows a zero frame on the next cycle.
    if (!cyclic) {
      return;
    }
  } catch (const std::exception & e) {
    requestHold(e.what());
    return;
  }

  if (phase_ == Phase::stopping && !pose_captured_) {
    // Capture only after a successful zero-velocity exchange.
    capturePose();
    pose_captured_ = true;
  }
  if (verified_) {
    if (phase_ == Phase::starting) {
      phase_ = Phase::position;
    } else if (phase_ == Phase::arming) {
      phase_ = Phase::velocity;
      sequence_ = sequence;
      last_result_ = now;
      RCLCPP_INFO(logger_, "VELOCITY verified on all seven actuators");
    } else if (phase_ == Phase::stopping) {
      phase_ = Phase::held;
      RCLCPP_INFO(logger_, "POSITION hold confirmed on all seven actuators");
    }
    verified_ = false;
  } else if (allow_transition && !mode_request_.valid()) {
    try {
      if (phase_ == Phase::arming) {
        setMode(api::ActuatorConfig::VELOCITY, false);
      } else if (phase_ == Phase::stopping && now >= next_retry_) {
        setMode(api::ActuatorConfig::POSITION, false);
      }
    } catch (const std::exception & e) {
      requestHold(e.what());
      next_retry_ = now + 250ms;
    }
  }
}
}  // namespace kortex_driver
