#ifndef KORTEX_DRIVER__VELOCITY_MODE_HPP_
#define KORTEX_DRIVER__VELOCITY_MODE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <string>
#include <vector>

#include "ActuatorConfig.pb.h"
#include "BaseCyclic.pb.h"
#include "rclcpp/logger.hpp"

namespace kortex_driver
{
class VelocityMode
{
public:
  using Clock = std::chrono::steady_clock;
  using Feedback = Kinova::Api::BaseCyclic::Feedback;
  using Command = Kinova::Api::BaseCyclic::Command;
  using Mode = Kinova::Api::ActuatorConfig::ControlMode;
  static constexpr std::size_t axes = 7;

  struct JointLimit
  {
    double speed;
    double lower;
    double upper;
  };

  struct Link
  {
    std::function<Feedback()> feedback;
    std::function<Feedback(const Command &)> refresh;
    std::function<void()> enter_low_level;
    std::function<void(unsigned int, Mode)> set_mode;
    std::function<Mode(unsigned int)> get_mode;
  };

  VelocityMode(
    Link link, std::array<JointLimit, axes> limits, std::chrono::milliseconds result_timeout,
    bool has_gripper, rclcpp::Logger logger);
  ~VelocityMode();
  void begin();
  bool startVelocity();
  void requestHold(const char * reason);
  void tick(
    Clock::time_point now, double period, const std::vector<double> & speeds, double sequence,
    double gripper_position, double gripper_speed, double gripper_force,
    bool allow_transition = true);
  bool ready() const;
  bool waiting() const;
  bool locked() const { return locked_.load(); }
  bool holding() const;
  const Feedback & feedback() const { return feedback_; }
  bool transitionPending() const { return mode_request_.valid(); }
  void finishModeRequests();

private:
  enum class Phase { starting, position, arming, velocity, stopping, held };
  void setMode(Mode mode, bool enter_low_level);
  void capturePose();
  bool valid(const Feedback & sample) const;
  bool compatible() const;
  bool checkResult(Clock::time_point now, const std::vector<double> & speeds, double sequence);
  void populateFrame(
    bool move, double period, const std::vector<double> & speeds, double gripper_position,
    double gripper_speed, double gripper_force);

  Link link_;
  std::array<JointLimit, axes> limits_;
  std::chrono::milliseconds result_timeout_;
  bool has_gripper_;
  rclcpp::Logger logger_;
  std::atomic<Phase> phase_{Phase::starting};
  Phase requested_phase_ = Phase::starting;
  std::atomic<bool> locked_{false};
  std::atomic<bool> low_level_confirmed_{false};
  std::future<void> mode_request_;
  bool verified_ = false;
  bool pose_captured_ = false;
  bool seen_result_ = false;
  double sequence_ = 0.0;
  Clock::time_point last_result_{};
  Clock::time_point next_retry_{};
  Feedback feedback_;
  Command frame_;
  std::array<float, axes> position_hold_{};
  float gripper_hold_ = 0.0F;
};
}  // namespace kortex_driver
#endif
