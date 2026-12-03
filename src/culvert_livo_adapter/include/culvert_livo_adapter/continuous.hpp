#pragma once

#include "culvert_livo_adapter/directional.hpp"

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
  double moving_relock_m = .25;
  double moving_relock_max_age = 5.;
  double moving_relock_max_distance = 3.5;
  double moving_consensus_m = .05;
  double moving_consensus_rad = .0174532925;
  double moving_consensus_gap = .75;
  double consensus_min_spacing = .08;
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

struct AnchorDelta
{
  double metres;
  double radians;

  bool within(double max_metres, double max_radians) const
  {
    return metres <= max_metres && radians <= max_radians;
  }
};

inline AnchorDelta anchor_delta(
  const Transform &anchor, const Transform &suggested, const Transform &base)
{
  // Evaluate both anchors at the same base position, including the lever arm of rotation.
  return {(anchor * base.translation() - suggested * base.translation()).norm(),
    angle(anchor, suggested)};
}

class ReplayLocalCadence
{
public:
  static constexpr int64_t max_input_age_ns = 350000000;
  static constexpr double max_eligible_age_s = .40;

  void observe(int64_t measurement_step_ns, int64_t arrival_step_ns, bool valid_twist)
  {
    if (!valid_twist || measurement_step_ns < 75000000 || measurement_step_ns > 125000000 ||
      arrival_step_ns < 20000000 || arrival_step_ns > max_arrival_age_ns)
    {
      reset();
      return;
    }
    consecutive_ = std::min(required_, consecutive_ + 1);
  }

  bool healthy(int64_t arrival_age_ns) const
  {
    return consecutive_ == required_ && arrival_age_ns >= 0 &&
      arrival_age_ns <= max_arrival_age_ns;
  }

  void reset() { consecutive_ = 0; }

private:
  static constexpr int required_ = 3;
  static constexpr int64_t max_arrival_age_ns = 220000000;
  int consecutive_ = 0;
};

class Continuous
{
public:
  explicit Continuous(Limits limits = {}) : limits_(limits) {}

  bool local(int64_t stamp, const Transform &pose, int64_t measurement_now = 0,
    int64_t monotonic_now = 0)
  {
    if (fault_) return false;
    const int64_t now = std::max(stamp, measurement_now);
    const int64_t steady = monotonic_now > 0 ? monotonic_now : stamp;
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
      if (dt > limits_.local_timeout || steady <= last_local_steady_ ||
        elapsed(steady, last_local_steady_) > limits_.local_timeout)
      {
        directional_chain_start_ = stamp;
        revoke_directional();
      }
      if (dt > limits_.chain_gap) {
        samples_.clear();
        clear_global();
        reanchor_ = true;
        clear_stationary();
      } else if (dt > limits_.local_timeout) {
        clear_stationary();
        if (pending_) pending_->count = 0;
      } else {
        twist = difference(previous.pose, pose, dt, .001, limits_.local_timeout);
      }
    } else {
      directional_chain_start_ = stamp;
    }
    if (twist && twist->linear.norm() <= .05 && twist->angular.norm() <= .10) {
      if (!stationary_since_) stationary_since_ = samples_.back().stamp;
    } else {
      clear_stationary();
    }
    samples_.push_back({stamp, pose, distance, twist});
    last_local_steady_ = steady;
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
      update_directional(now, steady, dt, pose);
    }
    return true;
  }

  std::string correct(int64_t stamp, const Transform &map_base, int64_t measurement_now = 0,
    int64_t monotonic_now = 0)
  {
    if (fault_) return "fault";
    if (stamp <= last_seen_) return "old_global_stamp";
    if (!latest() || stamp > latest()->stamp) return "await_local_bracket";
    last_seen_ = stamp;
    const auto reference = interpolate(stamp);
    if (!reference) return "no_local_bracket";
    const auto &local = *latest();
    const int64_t now = std::max(measurement_now, local.stamp);
    const int64_t steady = monotonic_now > 0 ? monotonic_now : now;
    // A delayed same-stamp correction can update the target while status() withholds
    // the lease for stale local motion. A direct stationary reanchor needs fresh proof.
    if (applied_ && !local.twist) {
      return "local_unqualified_for_correction";
    }
    if (budget_exceeded(elapsed(now, stamp), local.distance - reference->distance)) {
      return "correction_budget_exceeded";
    }

    const Transform suggested = map_base * reference->pose.inverse();
    std::optional<Consensus> consensus;
    if (reanchor_) {
      consensus = Consensus::stationary;
    } else if (applied_) {
      const auto published = anchor_delta(*anchor(), suggested, local.pose);
      const auto innovation = anchor_delta(*target_, suggested, local.pose);
      if (!published.within(limits_.hard_m, limits_.hard_rad) ||
        !innovation.within(limits_.hard_m, limits_.hard_rad))
      {
        pending_.reset();
        blocked_ = true;
        revoke_directional();
        return "global_outlier";
      }

      const double age = elapsed(now, last_global_);
      const double distance = local.distance - global_distance_;
      const bool exhausted = budget_exceeded(age, distance);
      const bool conflict = blocked_ || directional_conflict_;
      const bool stationary_pending = pending_ && pending_->kind == Consensus::stationary;
      const bool small = innovation.within(limits_.small_m, limits_.small_rad);
      const bool bounded = published.within(limits_.moving_relock_m, limits_.small_rad) &&
        innovation.within(limits_.moving_relock_m, limits_.small_rad);
      // Use the longer horizon only to classify a new correction after an interruption.
      // The old anchor's travel and time budgets still decide eligibility independently.
      const bool recent_recovery = (exhausted || age > limits_.tracking_age) &&
        age <= limits_.moving_relock_max_age && distance <= limits_.moving_relock_max_distance;
      const bool moving_relock = bounded && recent_recovery && !conflict && !stationary_pending;
      if (!bounded || (!small && !moving_relock) ||
        ((stationary_pending || conflict) && !published.within(limits_.small_m, limits_.small_rad)))
      {
        consensus = Consensus::stationary;
      } else if (!small) {
        consensus = Consensus::moving;
      } else if (conflict || exhausted || pending_) {
        consensus = Consensus::small;
      }
    }
    if (consensus) {
      if (!confirm(*consensus, suggested, stamp, local.pose)) return awaiting(*consensus);
      const bool stationary = *consensus == Consensus::stationary;
      if (stationary && (elapsed(now, local.stamp) > limits_.local_timeout ||
        !stationary_since_ || stamp < stationary_since_ ||
        elapsed(local.stamp, stationary_since_) < limits_.settle_s))
      {
        return awaiting(*consensus);
      }
      apply(stamp, reference->distance, suggested, stationary, steady);
      hold_until_ = now + static_cast<int64_t>(limits_.settle_s * 1e9);
      if (stationary) return "reanchored";
      return *consensus == Consensus::moving ? "relocked_moving" : "relocked";
    }
    const bool first = !applied_;
    apply(stamp, reference->distance, suggested, first, steady);
    return first ? "initialized" : "accepted";
  }

  std::string correct_directional(const DirectionalFix &fix, const Transform &base_from_lidar,
    int64_t measurement_now = 0, int64_t monotonic_now = 0)
  {
    if (fault_) return "fault";
    if (fix.full_anchor_stamp <= 0 || fix.stamp <= fix.full_anchor_stamp ||
      fix.valid_until <= fix.stamp)
    {
      return "directional_invalid_stamp_or_lease";
    }
    if (fix.stamp <= last_directional_seen_) return "old_directional_stamp";
    if (fix.full_anchor_stamp < last_global_) return "directional_anchor_mismatch";
    if (fix.full_anchor_stamp > last_global_) return "await_full_anchor";
    if (!latest() || fix.stamp > latest()->stamp) return "await_local_bracket";
    const auto &local = *latest();
    const int64_t now = std::max(measurement_now, local.stamp);
    const int64_t steady = monotonic_now > 0 ? monotonic_now : now;
    last_directional_seen_ = fix.stamp;

    if (last_global_ < directional_chain_start_) return "directional_odometry_chain_changed";
    if (!target_ || blocked_ || reanchor_ || pending_ || directional_conflict_ || now < hold_until_) {
      return "directional_no_trusted_full_anchor";
    }
    if (!directional_local_ready(steady)) return "directional_local_unqualified";
    const auto reference = interpolate(fix.stamp);
    if (!reference) return "directional_no_local_bracket";
    const auto weak = horizontal_weak_axis(fix.weak_axis_map);
    if (!weak || !fix.map_lidar.matrix().allFinite() || !base_from_lidar.matrix().allFinite() ||
      !std::isfinite(fix.longitudinal_uncertainty_m) || fix.longitudinal_uncertainty_m < 0.)
    {
      revoke_directional();
      return "directional_invalid_geometry_or_uncertainty";
    }
    // A directional observation cannot improve the longitudinal bound of this full anchor.
    double uncertainty = fix.longitudinal_uncertainty_m;
    if (direction_) {
      const double previous_bound = direction_->uncertainty +
        longitudinal_growth(reference->distance - direction_->distance, elapsed(fix.stamp, direction_->stamp));
      uncertainty = std::max(uncertainty, previous_bound);
    }
    if (!directional_budget(now, steady, reference->distance, fix.stamp, uncertainty))
    {
      revoke_directional();
      return "directional_budget_exhausted";
    }
    const int64_t until = std::min({fix.valid_until, fix.stamp + directional_fix_lease_ns_,
      last_global_ + directional_full_age_ns_});
    if (now >= until) return "directional_expired";

    // Lock the corridor axis to the accepted episode. Reversing its sign describes the same line.
    if (direction_ && std::abs(direction_->axis.dot(*weak)) < .9961946981) {
      return block_directional("directional_axis_conflict");
    }
    const Vector axis = direction_ ? direction_->axis : *weak;
    const Transform predicted = *target_ * reference->pose * base_from_lidar;
    const Vector innovation = fix.map_lidar.translation() - predicted.translation();
    const double lateral = innovation.dot(Vector::UnitZ().cross(axis));
    const double yaw = map_yaw_innovation(predicted, fix.map_lidar);
    if (!innovation.allFinite() || !std::isfinite(yaw) ||
      std::abs(innovation.dot(axis)) > .35 || std::abs(innovation.z()) > .15 ||
      std::abs(lateral) > limits_.small_m || std::abs(yaw) > limits_.small_rad ||
      angle(predicted, fix.map_lidar) > limits_.hard_rad ||
      (direction_ && (std::abs(lateral - direction_->lateral_target) > limits_.small_m ||
        std::abs(yaw - direction_->yaw_target) > limits_.small_rad)))
    {
      return block_directional("directional_innovation_conflict");
    }
    const double previous_lateral = direction_ ? direction_->lateral : 0.;
    const double previous_yaw = direction_ ? direction_->yaw : 0.;
    direction_ = Direction{axis, base_from_lidar, fix.stamp, until, steady + (until - now),
      reference->distance, uncertainty, lateral, yaw,
      previous_lateral, previous_yaw};
    return "directional_accepted";
  }

  void revoke_directional()
  {
    if (direction_) direction_->until = 0;
  }

  Status status(int64_t now, bool allow_delayed_replay = false, int64_t monotonic_now = 0) const
  {
    const double age = last_global_ ? elapsed(now, last_global_) : -1.;
    const double distance = latest() && last_global_ ? latest()->distance - global_distance_ : -1.;
    auto state = [&](State value, const char *reason) { return Status{value, reason, age, distance}; };
    if (fault_) return state(State::fault, fault_);
    if (!latest()) return state(State::uninitialized, "waiting_local");
    const double local_age = elapsed(now, latest()->stamp);
    const bool delayed = local_age > limits_.local_timeout;
    if (!latest()->twist ||
      (delayed && (!allow_delayed_replay || local_age > ReplayLocalCadence::max_eligible_age_s)))
    {
      return state(State::degraded, "local_stale_or_twist_unavailable");
    }
    if (pending_) return state(State::relocking, awaiting(pending_->kind));
    if (reanchor_) return state(State::relocking, awaiting(Consensus::stationary));
    if (blocked_) return state(State::lost, "global_outlier");
    if (now < hold_until_) return state(State::relocking, "relock_hold");
    if (!applied_) return state(State::uninitialized, "waiting_global");
    if (directional_conflict_) return state(State::degraded, directional_conflict_);
    const int64_t steady = monotonic_now > 0 ? monotonic_now : now;
    if (directional_live(now, steady)) return state(State::propagating, "directional_propagating");
    if (budget_exceeded(age, distance)) {
      return state(State::lost, "propagation_budget_exceeded");
    }
    if (directional_output_) return state(State::degraded, "directional_lease_unavailable");
    if (delayed) return state(State::propagating, "delayed_replay_local");
    if (age > limits_.tracking_age) return state(State::propagating, "propagating_local");
    if (!anchor_residual().within(limits_.small_m, limits_.small_rad)) {
      return state(State::propagating, "smoothing_confirmed_correction");
    }
    return state(State::tracking, "fresh_global");
  }

  void fault(const char *reason) { fault_ = reason; }
  bool faulted() const { return fault_ != nullptr; }
  void clear_global()
  {
    applied_.reset();
    target_.reset();
    pending_.reset();
    clear_directional();
    last_seen_ = last_global_ = hold_until_ = 0;
    full_steady_ = 0;
    blocked_ = reanchor_ = false;
  }
  void reset() { *this = Continuous(limits_); }

  const std::optional<Transform> &anchor() const
  {
    return directional_output_ ? directional_output_ : applied_;
  }
  const Sample *latest() const { return samples_.empty() ? nullptr : &samples_.back(); }
  int64_t last_global() const { return last_global_; }
  int64_t last_directional_seen() const { return last_directional_seen_; }
  int consensus_votes() const { return pending_ ? pending_->count : 0; }
  AnchorDelta anchor_residual() const
  {
    if (!applied_ || !latest()) return {-1., -1.};
    return anchor_delta(*applied_, *target_, latest()->pose);
  }

private:
  static constexpr int64_t directional_full_age_ns_ = 6000000000;
  static constexpr int64_t directional_fix_lease_ns_ = 1050000000;
  static constexpr double directional_path_m_ = 5.;
  static constexpr double directional_uncertainty_m_ = .22;

  enum class Consensus { small, moving, stationary };

  struct Pending
  {
    Transform first;
    int64_t stamp;
    int count;
    Consensus kind;
  };

  struct Direction
  {
    Vector axis;
    Transform base_from_lidar;
    int64_t stamp, until, steady_until;
    double distance, uncertainty, lateral_target, yaw_target, lateral, yaw;
  };

  static double longitudinal_growth(double distance, double age)
  {
    return .035 * distance + .004 * age;
  }

  bool directional_budget(int64_t now, int64_t steady, double fix_distance,
    int64_t fix_stamp, double reported_uncertainty) const
  {
    const auto age = now - last_global_;
    const auto wall_age = steady - full_steady_;
    const double distance = latest()->distance - global_distance_;
    if (last_global_ < directional_chain_start_ || age < 0 || age >= directional_full_age_ns_ ||
      wall_age < 0 || wall_age >= directional_full_age_ns_ ||
      distance < 0. || distance >= directional_path_m_)
    {
      return false;
    }
    const double full_growth = longitudinal_growth(distance, elapsed(now, last_global_));
    const double since_fix = longitudinal_growth(
      latest()->distance - fix_distance, elapsed(now, fix_stamp));
    return std::max(full_growth, reported_uncertainty + since_fix) <= directional_uncertainty_m_;
  }

  bool directional_live(int64_t now, int64_t steady) const
  {
    return direction_ && directional_local_ready(steady) && !pending_ && !blocked_ && !reanchor_ &&
      !directional_conflict_ && now >= hold_until_ && now >= direction_->stamp &&
      now < direction_->until && steady < direction_->steady_until &&
      directional_budget(now, steady, direction_->distance, direction_->stamp, direction_->uncertainty);
  }

  bool directional_local_ready(int64_t steady) const
  {
    return latest() && latest()->twist && steady >= last_local_steady_ &&
      elapsed(steady, last_local_steady_) <= limits_.local_timeout;
  }

  const char *block_directional(const char *reason)
  {
    revoke_directional();
    directional_conflict_ = reason;
    return reason;
  }

  void clear_directional()
  {
    direction_.reset();
    directional_output_.reset();
    directional_conflict_ = nullptr;
    last_directional_seen_ = 0;
  }

  void update_directional(int64_t now, int64_t steady, double dt, const Transform &base_in_odom)
  {
    if (!direction_) return;
    const bool active = directional_live(now, steady);
    const double translation_step = .10 * dt;
    const double yaw_step = limits_.small_rad * dt;
    auto &d = *direction_;
    d.lateral += std::clamp((active ? d.lateral_target : 0.) - d.lateral,
      -translation_step, translation_step);
    d.yaw += std::clamp((active ? d.yaw_target : 0.) - d.yaw, -yaw_step, yaw_step);
    if (d.lateral == 0. && d.yaw == 0.) {
      directional_output_.reset();
      return;
    }
    const Vector pivot = (base_in_odom * d.base_from_lidar).translation();
    directional_output_ = apply_directional_overlay(*applied_, pivot, d.axis, d.lateral, d.yaw);
  }

  bool budget_exceeded(double age, double distance) const
  {
    return age > limits_.propagation_age || distance > limits_.propagation_distance;
  }

  static const char *awaiting(Consensus kind)
  {
    switch (kind) {
      case Consensus::small: return "await_relock_consensus";
      case Consensus::moving: return "await_moving_consensus";
      case Consensus::stationary: return "await_stationary_consensus";
    }
    return "await_relock_consensus";
  }

  bool confirm(Consensus kind, const Transform &suggested, int64_t stamp, const Transform &base)
  {
    const bool stationary = kind == Consensus::stationary;
    const int required = kind == Consensus::small ? 2 : 3;
    const double max_gap = stationary ? limits_.propagation_age : limits_.moving_consensus_gap;
    const double max_m = stationary ? limits_.small_m : limits_.moving_consensus_m;
    const double max_rad = stationary ? limits_.small_rad : limits_.moving_consensus_rad;
    if (!pending_ || pending_->count == 0 || pending_->kind != kind ||
      elapsed(stamp, pending_->stamp) > max_gap ||
      !anchor_delta(pending_->first, suggested, base).within(max_m, max_rad))
    {
      pending_ = Pending{suggested, stamp, 1, kind};
      return false;
    }
    if (elapsed(stamp, pending_->stamp) < limits_.consensus_min_spacing) return false;
    pending_->stamp = stamp;
    pending_->count = std::min(required, pending_->count + 1);
    return pending_->count >= required;
  }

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

  void apply(int64_t stamp, double distance, const Transform &anchor, bool direct, int64_t steady)
  {
    // A new full anchor takes ownership from the transform already published.
    if (!direct && directional_output_) applied_ = *directional_output_;
    clear_directional();
    target_ = anchor;
    if (direct) applied_ = anchor;
    last_global_ = stamp;
    full_steady_ = steady;
    global_distance_ = distance;
    pending_.reset();
    blocked_ = reanchor_ = false;
  }

  void clear_stationary() { stationary_since_ = 0; }

  Limits limits_;
  std::deque<Sample> samples_;
  std::optional<Transform> applied_, target_;
  std::optional<Pending> pending_;
  std::optional<Direction> direction_;
  std::optional<Transform> directional_output_;
  const char *fault_ = nullptr;
  const char *directional_conflict_ = nullptr;
  bool blocked_ = false, reanchor_ = false;
  int64_t last_seen_ = 0, last_global_ = 0, hold_until_ = 0, stationary_since_ = 0;
  int64_t full_steady_ = 0, last_local_steady_ = 0;
  int64_t directional_chain_start_ = 0, last_directional_seen_ = 0;
  double global_distance_ = 0.;
};
}  // namespace culvert
