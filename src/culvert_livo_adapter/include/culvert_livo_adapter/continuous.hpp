#pragma once

#include "culvert_livo_adapter/kinematics.hpp"

#include <algorithm>
#include <deque>
#include <string>

namespace culvert
{
inline double elapsed(int64_t end, int64_t begin) { return (end - begin) * 1e-9; }
inline double angle(const Transform &a, const Transform &b)
{
  return Quaternion(a.linear()).angularDistance(Quaternion(b.linear()));
}

enum class State : uint8_t { uninitialized, tracking, propagating, degraded, lost, relocking, fault };

struct Limits
{
  double local_timeout = .25;
  double chain_gap = .50;
  double tracking_age = .85;
  double propagation_age = 1.8;
  double propagation_distance = 1.;
  double max_local_speed = 3.;
  double max_local_turn = 4.;
  double small_m = .15;
  double small_rad = .0523598776;
  double hard_m = 1.;
  double hard_rad = .261799388;
  double settle_s = .30;
};

struct Sample
{
  int64_t stamp;
  Transform pose;
  double distance;
  std::optional<Twist> twist;
};

struct Status
{
  State state;
  const char *reason;
  double correction_age;
  double distance;
};

class Continuous
{
public:
  explicit Continuous(Limits limits = {}) : limits_(limits) {}

  bool local(int64_t stamp, const Transform &pose)
  {
    if (fault_) return false;
    std::optional<Twist> twist;
    double distance = 0.;
    if (!samples_.empty()) {
      const auto &previous = samples_.back();
      const double dt = elapsed(stamp, previous.stamp);
      if (dt <= 0) return false;
      const auto step = pose.translation() - previous.pose.translation();
      // Bound jumps even after a gap, when finite differencing has no valid support.
      const double trusted_dt = std::min(dt, limits_.chain_gap);
      if (step.norm() > limits_.max_local_speed * trusted_dt ||
        angle(previous.pose, pose) > limits_.max_local_turn * trusted_dt)
      {
        fault("local_pose_jump");
        return false;
      }
      distance = previous.distance + step.head<2>().norm();
      if (dt > limits_.chain_gap) {
        samples_.clear();
        clear_global();
        reanchor_ = true;
        clear_stationary();
      } else if (dt > limits_.local_timeout) {
        clear_stationary();
      } else {
        twist = difference(previous.pose, pose, dt, .001, limits_.local_timeout);
      }
    }
    if (twist && twist->linear.norm() <= .05 && twist->angular.norm() <= .10) {
      if (!stationary_since_) stationary_since_ = samples_.back().stamp;
    } else {
      clear_stationary();
    }
    samples_.push_back({stamp, pose, distance, twist});
    while (samples_.size() > 2 && (elapsed(stamp, samples_[1].stamp) > 4. ||
      samples_.size() > 512)) samples_.pop_front();
    if (twist && target_ && applied_) {
      const double dt = elapsed(stamp, samples_[samples_.size() - 2].stamp);
      const Transform current = *applied_ * pose;
      const Transform desired = *target_ * pose;
      Transform next = current;
      const Vector delta = desired.translation() - current.translation();
      const double rad = angle(current, desired);
      if (delta.norm() > 0.) next.translation() += delta * std::min(1., .10 * dt / delta.norm());
      if (rad > 0.) {
        next.linear() = Quaternion(current.linear()).slerp(
          std::min(1., limits_.small_rad * dt / rad), Quaternion(desired.linear())).toRotationMatrix();
      }
      applied_ = next * pose.inverse();
    }
    return true;
  }

  std::string correct(int64_t stamp, const Transform &map_base)
  {
    if (fault_) return "fault";
    if (stamp <= last_seen_) return "old_global_stamp";
    if (!latest() || stamp > latest()->stamp) return "await_local_bracket";
    last_seen_ = stamp;
    const auto reference = interpolate(stamp);
    if (!reference) return "no_local_bracket";

    const Transform suggested = map_base * reference->pose.inverse();
    const auto near = [&](const Transform &anchor, double metres, double radians) {
      return ((suggested * latest()->pose).translation() -
        (anchor * latest()->pose).translation()).norm() <= metres && angle(anchor, suggested) <= radians;
    };
    if (applied_ && !near(*applied_, limits_.hard_m, limits_.hard_rad)) {
      // Preserve a valid previous anchor, but immediately revoke the lease.
      pending_.reset();
      blocked_ = true;
      return "global_outlier";
    }
    const bool large = applied_ && !near(*applied_, limits_.small_m, limits_.small_rad);
    const Status current = status(latest()->stamp);
    const bool recovering = blocked_ || current.state == State::lost || pending_.has_value();
    if (large || reanchor_ || (applied_ && recovering)) {
      const bool require_stop = large || reanchor_;
      if (!pending_ || pending_->stop != require_stop ||
        elapsed(stamp, pending_->stamp) > limits_.propagation_age ||
        !near(pending_->first, limits_.small_m, limits_.small_rad))
      {
        pending_ = Pending{suggested, stamp, 1, require_stop};
      } else {
        pending_->stamp = stamp;
        ++pending_->count;
      }
      const bool stopped = stationary_since_ && stamp >= stationary_since_ &&
        elapsed(latest()->stamp, stationary_since_) >= limits_.settle_s;
      if (pending_->count < (require_stop ? 3 : 2) || (require_stop && !stopped)) {
        return require_stop ? "await_stationary_consensus" : "await_relock_consensus";
      }
      apply(stamp, reference->distance, suggested, require_stop);
      hold_until_ = latest()->stamp + static_cast<int64_t>(limits_.settle_s * 1e9);
      return require_stop ? "reanchored" : "relocked";
    }
    const bool first = !applied_;
    apply(stamp, reference->distance, suggested, first);
    return first ? "initialized" : "accepted";
  }

  Status status(int64_t now) const
  {
    const double age = last_global_ ? elapsed(now, last_global_) : -1.;
    const double distance = latest() && last_global_ ? latest()->distance - global_distance_ : -1.;
    auto state = [&](State value, const char *reason) { return Status{value, reason, age, distance}; };
    if (fault_) return state(State::fault, fault_);
    if (!latest()) return state(State::uninitialized, "waiting_local");
    if (elapsed(now, latest()->stamp) > limits_.local_timeout || !latest()->twist) {
      return state(State::degraded, "local_stale_or_twist_unavailable");
    }
    if (pending_ || reanchor_ || now < hold_until_) return state(State::relocking, "relock_hold");
    if (blocked_) return state(State::lost, "global_outlier");
    if (!applied_) return state(State::uninitialized, "waiting_global");
    if (age > limits_.propagation_age || distance > limits_.propagation_distance) {
      return state(State::lost, "propagation_budget_exceeded");
    }
    if (age > limits_.tracking_age) return state(State::propagating, "propagating_local");
    return state(State::tracking, "fresh_global");
  }

  void fault(const char *reason) { fault_ = reason; }
  bool faulted() const { return fault_ != nullptr; }
  void clear_global()
  {
    applied_.reset();
    target_.reset();
    pending_.reset();
    last_seen_ = last_global_ = hold_until_ = 0;
    blocked_ = reanchor_ = false;
  }
  void reset() { *this = Continuous(limits_); }

  const std::optional<Transform> &anchor() const { return applied_; }
  const Sample *latest() const { return samples_.empty() ? nullptr : &samples_.back(); }
  int64_t last_global() const { return last_global_; }

private:
  struct Pending
  {
    Transform first;
    int64_t stamp;
    int count;
    bool stop;
  };

  std::optional<Sample> interpolate(int64_t stamp) const
  {
    const auto next = std::lower_bound(samples_.begin(), samples_.end(), stamp,
      [](const Sample &sample, int64_t time) { return sample.stamp < time; });
    if (next == samples_.end()) return {};
    if (next->stamp == stamp) return *next;
    if (next == samples_.begin()) return {};
    const auto &prev = *std::prev(next);
    const double dt = elapsed(next->stamp, prev.stamp);
    if (dt > limits_.local_timeout) return {};
    const double u = elapsed(stamp, prev.stamp) / dt;
    Transform pose = Transform::Identity();
    pose.translation() = (1. - u) * prev.pose.translation() + u * next->pose.translation();
    pose.linear() = Quaternion(prev.pose.linear()).slerp(u, Quaternion(next->pose.linear())).toRotationMatrix();
    return Sample{stamp, pose, (1. - u) * prev.distance + u * next->distance, {}};
  }

  void apply(int64_t stamp, double distance, const Transform &anchor, bool direct)
  {
    target_ = anchor;
    if (direct) applied_ = anchor;
    last_global_ = stamp;
    global_distance_ = distance;
    pending_.reset();
    blocked_ = reanchor_ = false;
  }

  void clear_stationary() { stationary_since_ = 0; }

  Limits limits_;
  std::deque<Sample> samples_;
  std::optional<Transform> applied_, target_;
  std::optional<Pending> pending_;
  const char *fault_ = nullptr;
  bool blocked_ = false, reanchor_ = false;
  int64_t last_seen_ = 0, last_global_ = 0, hold_until_ = 0, stationary_since_ = 0;
  double global_distance_ = 0.;
};
}  // namespace culvert
