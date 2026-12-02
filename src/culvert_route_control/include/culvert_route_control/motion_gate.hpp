#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

namespace culvert_route_control {

using Milliseconds = int64_t;
struct Localization {
  uint8_t state{};
  bool eligible{};
  bool motion_allowed{};
  double virtual_speed{};
  double recommended_speed{};
  uint16_t lease_ms{};
};
struct Velocity { double v{}, w{}; };

class MotionGate {
public:
  explicit MotionGate(bool virtual_only) : virtual_only_(virtual_only) {}

  bool armed() const { return armed_; }
  const std::string & reason() const { return reason_; }
  const Localization & localization() const { return localization_; }
  Velocity output() const { return output_; }

  double ceiling() const {
    const double value = virtual_only_ ? localization_.virtual_speed : localization_.recommended_speed;
    if (!std::isfinite(value) || value <= 0.0) return 0.0;
    return std::min(value, localization_.state == 2 ? 0.15 : 0.25);
  }

  std::string inhibit(Milliseconds now) const {
    if (estop_) return "estop";
    if (manual_) return "manual_override";
    if (danger_) return "obstacle_danger";
    if (!local_deadline_ || now >= *local_deadline_) return "localization_lease_expired";
    if (localization_.state != 1 && localization_.state != 2) return "localization_state";
    if (!(virtual_only_ ? localization_.eligible : localization_.motion_allowed) || ceiling() <= 0.0) {
      return "localization_denied";
    }
    if (!cloud_time_ || now - *cloud_time_ >= 750) return "observation_timeout";
    return {};
  }

  void observe_localization(Localization value, Milliseconds now) {
    localization_ = value;
    local_deadline_ = now + std::min<uint16_t>(value.lease_ms, 250);
    enforce(now);
  }

  void observe_cloud(Milliseconds now) { cloud_time_ = now; }
  void set_estop(bool value) { estop_ = value; if (value) stop("estop"); }
  void set_manual(bool value) { manual_ = value; if (value) stop("manual_override"); }
  void set_danger(bool value) { danger_ = value; if (value) stop("obstacle_danger"); }

  bool arm(int direction, double speed, Milliseconds now) {
    if (armed_) return false;
    if ((direction != 1 && direction != -1) || !std::isfinite(speed) || speed <= 0.0 || speed > 0.25) {
      stop("invalid_segment");
      return false;
    }
    const auto block = inhibit(now);
    if (!block.empty()) { stop(block); return false; }
    direction_ = direction;
    segment_speed_ = speed;
    output_ = {};
    demand_ = {};
    command_deadline_ = now + 900;
    armed_ = true;
    reason_ = "armed";
    return true;
  }

  void stop(const std::string & reason) {
    armed_ = false;
    demand_ = {};
    output_ = {};
    reason_ = reason;
  }

  void command(double v, double w, Milliseconds now) {
    enforce(now);
    if (!armed_) return;
    if (!std::isfinite(v) || !std::isfinite(w)) {
      stop("invalid_command");
      return;
    }
    if (v * direction_ < -0.005) {
      stop("wrong_direction");
      return;
    }
    demand_ = v * direction_ > 0.001 ? Velocity{v, w} : Velocity{};
    command_deadline_ = now + 350;
  }

  Velocity tick(Milliseconds now, double dt) {
    enforce(now);
    if (!armed_) return output_;

    const double linear_limit = std::min(ceiling(), segment_speed_);
    constexpr double angular_limit = 0.75;
    const double scale = 1.0 / std::max({
      1.0, std::abs(demand_.v) / linear_limit, std::abs(demand_.w) / angular_limit});
    const double step = std::clamp(dt, 0.0, 0.05);
    const double target_v = demand_.v * scale;
    const double linear_rate = std::abs(target_v) < std::abs(output_.v) ? 0.8 : 0.45;
    output_.v = std::clamp(
      approach(output_.v, target_v, linear_rate * step), -linear_limit, linear_limit);
    output_.w = approach(output_.w, demand_.w * scale, 2.5 * step);
    if (std::abs(output_.v) <= 0.001) output_.w = 0.0;
    return output_;
  }

private:
  static double approach(double current, double target, double bound) {
    return current + std::clamp(target - current, -bound, bound);
  }

  void enforce(Milliseconds now) {
    if (!armed_) return;
    const auto block = inhibit(now);
    if (!block.empty()) stop(block);
    else if (now >= command_deadline_) stop("cmd_timeout");
  }

  bool virtual_only_, armed_{}, estop_{}, manual_{}, danger_{};
  int direction_{};
  Localization localization_{};
  std::optional<Milliseconds> local_deadline_, cloud_time_;
  Milliseconds command_deadline_{};
  double segment_speed_{};
  Velocity demand_{}, output_{};
  std::string reason_{"startup_disabled"};
};

}  // namespace culvert_route_control
