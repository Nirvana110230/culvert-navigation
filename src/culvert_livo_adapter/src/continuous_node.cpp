#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <utility>

#include "culvert_livo_adapter/continuous.hpp"
#include "culvert_livo_adapter/msg/directional_fix.hpp"
#include "culvert_livo_adapter/msg/localization_status.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/qos.hpp"

using namespace std::chrono_literals;

namespace culvert
{
using Odom = nav_msgs::msg::Odometry;
using Fix = geometry_msgs::msg::PoseStamped;
using DirectionalMessage = culvert_livo_adapter::msg::DirectionalFix;
using WireStatus = culvert_livo_adapter::msg::LocalizationStatus;
using Tf = geometry_msgs::msg::TransformStamped;
using TfBatch = tf2_msgs::msg::TFMessage;
using Steady = std::chrono::steady_clock;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;

static int64_t ns(const builtin_interfaces::msg::Time &time)
{
  return static_cast<int64_t>(time.sec) * 1000000000 + time.nanosec;
}

static int64_t steady_ns(Steady::time_point now = Steady::now())
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
}

static std::optional<Transform> decode(const geometry_msgs::msg::Pose &p)
{
  return transform(Vector(p.position.x, p.position.y, p.position.z),
    Quaternion(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z));
}

template<typename Point>
void xyz(Point &out, const Vector &p)
{
  out.x = p.x();
  out.y = p.y();
  out.z = p.z();
}

static void rotation(geometry_msgs::msg::Quaternion &out, const Transform &t)
{
  const Quaternion q(t.linear());
  out.x = q.x();
  out.y = q.y();
  out.z = q.z();
  out.w = q.w();
}

static Tf tf(const Transform &t, const builtin_interfaces::msg::Time &time,
  const std::string &parent, const std::string &child)
{
  Tf result;
  result.header.stamp = time;
  result.header.frame_id = parent;
  result.child_frame_id = child;
  xyz(result.transform.translation, t.translation());
  rotation(result.transform.rotation, t);
  return result;
}

static Gid gid(const rmw_gid_t &id)
{
  Gid result;
  std::copy_n(id.data, result.size(), result.begin());
  return result;
}

class ContinuousNode final : public rclcpp::Node
{
public:
  ContinuousNode() : Node("culvert_continuous_localization")
  {
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument("use_sim_time=true required: supply the P1 measurement /clock");
    }
    const auto mode = declare_parameter<std::string>("profile", "disabled");
    const bool verified = declare_parameter<bool>("extrinsics_verified", false);
    const auto calibration = declare_parameter<std::string>("calibration_id", "");
    const bool enable = declare_parameter<bool>("enable_live_motion", false);
    offline_ = mode == "replay";
    allow_delayed_replay_ = declare_parameter<bool>("allow_delayed_replay_p1", false);
    const bool allow_directional_replay = declare_parameter<bool>("allow_directional_replay", false);
    if ((!offline_ && mode != "live" && mode != "live_test") ||
      (mode == "live" && (!verified || calibration.empty())) ||
      (enable && mode != "live") || (mode != "live" && verified))
    {
      throw std::invalid_argument("profile or extrinsic authorization invalid");
    }
    if (allow_delayed_replay_ && !offline_) {
      throw std::invalid_argument("allow_delayed_replay_p1 requires profile=replay");
    }
    if (allow_directional_replay && !offline_) {
      throw std::invalid_argument("allow_directional_replay requires profile=replay");
    }
    enabled_ = enable && verified;
    profile_ = mode;
    const auto g = declare_parameter<std::vector<double>>("p1_world_gravity", {0., 0., 0.});
    if (g.size() != 3) throw std::invalid_argument("p1_world_gravity needs xyz");
    const Vector down(g[0], g[1], g[2]);
    if (!down.allFinite() || down.norm() < 8. || down.norm() > 11.) {
      throw std::invalid_argument("supply the session-specific P1 world gravity vector in m/s²");
    }
    odom_from_world_.linear() = Quaternion::FromTwoVectors(down, -Vector::UnitZ()).toRotationMatrix();
    imu_from_base_ = parameter_transform("imu_from_base");
    imu_from_lidar_ = parameter_transform("imu_from_lidar");
    base_from_lidar_ = imu_from_base_.inverse() * imu_from_lidar_;
    const bool camera = declare_parameter<bool>("publish_camera_tf", false);
    const std::string camera_frame = declare_parameter<std::string>("camera_frame", "camera_optical_frame");
    if (camera && (camera_frame.empty() ||
      camera_frame == "map" || camera_frame == "odom" || camera_frame == "base_link" ||
      camera_frame == "imu" || camera_frame == "livo_lidar"))
    {
      throw std::invalid_argument("camera frame conflicts with TF ownership");
    }

    Limits limits;
    limits.max_local_speed = positive("max_local_speed_mps", 3.);
    limits.max_local_turn = positive("max_local_turn_radps", 4.);
    core_ = Continuous(limits);
    tracking_speed_ = positive("tracking_speed_mps", .25);
    propagation_speed_ = positive("propagation_speed_mps", .15);
    if (propagation_speed_ > tracking_speed_) throw std::invalid_argument("propagation speed exceeds tracking");
    max_global_age_ = positive("max_global_input_age_s", 1.10);
    position_variance_ = positive("position_variance_m2", .25);
    rotation_variance_ = positive("rotation_variance_rad2", .09);
    velocity_variance_ = positive("velocity_variance_m2ps2", .25);
    angular_variance_ = positive("angular_variance_rad2ps2", .25);

    odom_ = create_publisher<Odom>("/culvert/odom", 10);
    state_ = create_publisher<WireStatus>("/culvert/localization/status", 10);
    diag_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    tf_output_ = create_publisher<TfBatch>("/tf", tf2_ros::DynamicBroadcasterQoS());
    static_output_ = create_publisher<TfBatch>("/tf_static", tf2_ros::StaticBroadcasterQoS());
    TfBatch fixed;
    const builtin_interfaces::msg::Time static_stamp;
    fixed.transforms = {tf(imu_from_base_.inverse(), static_stamp, "base_link", "imu"),
      tf(imu_from_lidar_, static_stamp, "imu", "livo_lidar")};
    if (camera) {
      fixed.transforms.push_back(tf(parameter_transform("lidar_from_camera"), static_stamp,
        "livo_lidar", camera_frame));
    }
    if (camera) reserved_.push_back(camera_frame);
    static_output_->publish(fixed);
    auto monitor = [this](const TfBatch &message, const rclcpp::MessageInfo &info) {
      const auto author = gid(info.get_rmw_message_info().publisher_gid);
      if (author == gid(tf_output_->get_gid()) || author == gid(static_output_->get_gid())) return;
      for (const auto &edge : message.transforms) {
        if (std::find(reserved_.begin(), reserved_.end(), edge.child_frame_id) != reserved_.end()) {
          core_.fault("duplicate_tf_authority");
          heartbeat();
          return;
        }
      }
    };
    tf_monitor_ = create_subscription<TfBatch>("/tf", tf2_ros::DynamicListenerQoS().best_effort(), monitor);
    static_monitor_ = create_subscription<TfBatch>("/tf_static", tf2_ros::StaticListenerQoS(), monitor);

    // Read the clock topic directly for steady-time qualification and rollback detection.
    clock_ = create_subscription<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS(),
      [this](const rosgraph_msgs::msg::Clock &message, const rclcpp::MessageInfo &info) {
        const auto stamp = ns(message.clock);
        if (stamp <= 0 && !clock_stamp_) return;
        if (!same_writer(clock_writer_, info) || stamp < clock_stamp_) {
          core_.fault("measurement_clock_epoch_changed");
          heartbeat();
          return;
        }
        if (stamp > clock_stamp_) {
          clock_stamp_ = stamp;
          clock_wall_ = Steady::now();
        }
      });
    if (!offline_) {
      live_clock_health_ = create_subscription<std_msgs::msg::String>(
        "/culvert/localization/measurement_clock_health",
        rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::String &message) {
          if (message.data.find("_restart_required") != std::string::npos) {
            core_.fault("live_imu_clock_epoch_changed");
            heartbeat();
          }
        });
    }
    p1_ = create_subscription<Odom>("/culvert_source/state", rclcpp::SensorDataQoS(),
      [this](const Odom &msg, const rclcpp::MessageInfo &info) { local(msg, info); });
    fix_ = create_subscription<Fix>("/culvert_test/localization/map_pose", 16,
      [this](const Fix &msg, const rclcpp::MessageInfo &info) { global(msg, info); });
    if (allow_directional_replay) {
      directional_input_ = create_subscription<DirectionalMessage>(
        "/culvert_test/localization/directional_fix", 16,
        [this](const DirectionalMessage &msg, const rclcpp::MessageInfo &info) {
          directional(msg, info);
        });
    }
    reset_ = create_service<std_srvs::srv::Trigger>("/culvert/localization/reset_global",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = !core_.faulted();
        response->message = response->success ? "global anchor cleared; local odom retained" :
          "latched epoch fault; restart localization and its input epoch";
        if (response->success) {
          core_.clear_global();
          pending_.clear();
          directional_pending_.clear();
          global_after_ = clock_stamp_;
          heartbeat();
        }
      });
    watchdog_ = create_wall_timer(50ms, [this]() { heartbeat(); });
    parameters_ = add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> &) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false;
      result.reason = "localization parameters are fixed for the input epoch";
      return result;
    });
  }

private:
  static bool same_writer(std::optional<Gid> &writer, const rclcpp::MessageInfo &info)
  {
    const Gid incoming = gid(info.get_rmw_message_info().publisher_gid);
    if (!writer) writer = incoming;
    return *writer == incoming;
  }

  double positive(const std::string &name, double fallback)
  {
    const double value = declare_parameter<double>(name, fallback);
    if (!std::isfinite(value) || value <= 0.) throw std::invalid_argument(name);
    return value;
  }

  Transform parameter_transform(const std::string &name)
  {
    const auto t = declare_parameter<std::vector<double>>(name + "_xyz_m", std::vector<double>{});
    const auto q = declare_parameter<std::vector<double>>(name + "_xyzw", std::vector<double>{});
    auto result = extrinsic(t, q);
    if (!result) throw std::invalid_argument("invalid required extrinsic " + name);
    return *result;
  }

  bool advancing_clock() const
  {
    return clock_stamp_ > 0 && Steady::now() - clock_wall_ <= 250ms;
  }

  void local(const Odom &input, const rclcpp::MessageInfo &info)
  {
    const auto begin = Steady::now();
    const auto stamp = ns(input.header.stamp);
    if (!advancing_clock() || core_.faulted()) return;
    if (input.header.frame_id != "camera_init" || input.child_frame_id != "imu") {
      core_.fault("unexpected_p1_frame");
      heartbeat();
      return;
    }
    if (!same_writer(p1_writer_, info) || p1_->get_publisher_count() > 1 ||
      (core_.latest() && elapsed(core_.latest()->stamp, stamp) > .25))
    {
      core_.fault("p1_source_epoch_changed");
      heartbeat();
      return;
    }
    const auto pose = decode(input.pose.pose);
    const int64_t previous_stamp = core_.latest() ? core_.latest()->stamp : 0;
    const auto timing = check_stamp(stamp, previous_stamp, clock_stamp_,
      allow_delayed_replay_ ? ReplayLocalCadence::max_input_age_ns : 250000000, 100000000);
    if (!pose || timing != TimeStatus::valid) {
      ++local_rejected_;
      if (allow_delayed_replay_) {
        replay_cadence_.reset();
        heartbeat();
      }
      return;
    }
    const Transform base = odom_from_world_ * *pose * imu_from_base_;
    if (!core_.local(stamp, base, clock_stamp_, steady_ns(begin))) {
      ++local_rejected_;
      heartbeat();
      return;
    }
    if (allow_delayed_replay_ && previous_stamp > 0) {
      const auto arrival_step =
        std::chrono::duration_cast<std::chrono::nanoseconds>(begin - last_local_wall_).count();
      replay_cadence_.observe(stamp - previous_stamp, arrival_step, core_.latest()->twist.has_value());
    }
    last_local_wall_ = begin;
    process_pending();
    process_directional_pending();
    const auto &sample = *core_.latest();
    if (sample.twist) {
      Odom output;
      output.header = input.header;
      output.header.frame_id = "odom";
      output.child_frame_id = "base_link";
      xyz(output.pose.pose.position, base.translation());
      rotation(output.pose.pose.orientation, base);
      xyz(output.twist.twist.linear, sample.twist->linear);
      xyz(output.twist.twist.angular, sample.twist->angular);
      for (size_t i = 0; i < 6; ++i) {
        output.pose.covariance[7 * i] = i < 3 ? position_variance_ : rotation_variance_;
        output.twist.covariance[7 * i] = i < 3 ? velocity_variance_ : angular_variance_;
      }
      odom_->publish(output);
      TfBatch tree;
      tree.transforms.push_back(tf(base, input.header.stamp, "odom", "base_link"));
      if (core_.anchor()) {
        tree.transforms.push_back(tf(*core_.anchor(), input.header.stamp, "map", "odom"));
      }
      tf_output_->publish(tree);
      ++local_published_;
    }
    local_callback_ms_ = std::chrono::duration<double, std::milli>(Steady::now() - begin).count();
    heartbeat();
  }

  void global(const Fix &input, const rclcpp::MessageInfo &info)
  {
    if (!advancing_clock() || core_.faulted()) return;
    if (!same_writer(global_writer_, info)) {
      if (fix_->get_publisher_count() != 1) {
        core_.fault("multiple_global_sources");
        heartbeat();
        return;
      }
      core_.clear_global();
      pending_.clear();
      directional_pending_.clear();
      global_after_ = clock_stamp_;
      global_writer_.reset();
      same_writer(global_writer_, info);
    }
    const auto pose = decode(input.pose);
    const auto stamp = ns(input.header.stamp);
    if (!pose || input.header.frame_id != "map_gravity" || stamp <= global_after_ ||
      check_stamp(stamp, 0, clock_stamp_, static_cast<int64_t>(max_global_age_ * 1e9),
      100000000) != TimeStatus::valid)
    {
      ++global_rejected_;
      last_decision_ = "global_frame_pose_or_stamp_invalid";
      heartbeat();
      return;
    }
    if (pending_.size() >= 16) {
      pending_.pop_front();
      ++global_rejected_;
    }
    const Transform map_base = *pose * imu_from_lidar_.inverse() * imu_from_base_;
    auto position = std::upper_bound(pending_.begin(), pending_.end(), stamp,
      [](int64_t time, const auto &entry) { return time < entry.first; });
    pending_.insert(position, {stamp, map_base});
    process_pending();
    process_directional_pending();
    heartbeat();
  }

  void directional(const DirectionalMessage &input, const rclcpp::MessageInfo &info)
  {
    if (!advancing_clock() || core_.faulted()) return;
    if (!same_writer(directional_writer_, info) || directional_input_->get_publisher_count() > 1) {
      core_.fault("directional_source_epoch_changed");
      heartbeat();
      return;
    }
    const auto pose = decode(input.lidar_pose);
    const auto stamp = ns(input.header.stamp);
    if (!pose || input.header.frame_id != "map_gravity" || stamp <= global_after_ ||
      check_stamp(stamp, 0, clock_stamp_, static_cast<int64_t>(max_global_age_ * 1e9),
        100000000) != TimeStatus::valid)
    {
      if (stamp > core_.last_directional_seen()) core_.revoke_directional();
      ++directional_rejected_;
      directional_decision_ = "directional_frame_pose_or_stamp_invalid";
      heartbeat();
      return;
    }
    if (directional_pending_.size() >= 16) {
      directional_pending_.pop_front();
      ++directional_rejected_;
    }
    const auto &axis = input.weak_axis_map;
    DirectionalFix fix{stamp, ns(input.full_anchor_stamp), ns(input.valid_until), *pose,
      Vector(axis.x, axis.y, axis.z), input.longitudinal_uncertainty_m};
    auto position = std::upper_bound(directional_pending_.begin(), directional_pending_.end(), stamp,
      [](int64_t time, const auto &entry) { return time < entry.stamp; });
    directional_pending_.insert(position, std::move(fix));
    process_directional_pending();
    heartbeat();
  }

  void process_directional_pending()
  {
    if (directional_pending_.empty()) return;
    if (directional_input_->get_publisher_count() == 0) {
      core_.revoke_directional();
      directional_pending_.clear();
      return;
    }
    for (auto it = directional_pending_.begin(); it != directional_pending_.end();) {
      directional_decision_ = (clock_stamp_ >= it->valid_until ||
        elapsed(clock_stamp_, it->stamp) > max_global_age_) ? "directional_lease_expired_in_queue" :
        core_.correct_directional(*it, base_from_lidar_, clock_stamp_, steady_ns());
      if (directional_decision_ == "await_local_bracket" || directional_decision_ == "await_full_anchor") {
        ++it;
        continue;
      }
      if (directional_decision_ == "directional_accepted") ++directional_applied_;
      else ++directional_rejected_;
      it = directional_pending_.erase(it);
    }
  }

  void process_pending()
  {
    while (!pending_.empty()) {
      const auto &[stamp, pose] = pending_.front();
      const double age = elapsed(clock_stamp_, stamp);
      const auto before = core_.last_global();
      last_decision_ = age > max_global_age_ ? "expired_waiting_for_local" :
        core_.correct(stamp, pose, clock_stamp_, steady_ns());
      if (last_decision_ == "await_local_bracket") return;
      if (core_.last_global() != before) {
        ++global_applied_;
        global_input_age_s_ = age;
      } else if (last_decision_.rfind("await_", 0) != 0) {
        ++global_rejected_;
      }
      pending_.pop_front();
    }
  }

  void heartbeat()
  {
    const auto wall = Steady::now();
    const auto arrival_age = wall - last_local_wall_;
    const bool qualified_delay = allow_delayed_replay_ && replay_cadence_.healthy(
      std::chrono::duration_cast<std::chrono::nanoseconds>(arrival_age).count());
    if (directional_input_) {
      const auto count = directional_input_->get_publisher_count();
      if (count > 1 && !core_.faulted()) core_.fault("multiple_directional_sources");
      if (count == 0) {
        core_.revoke_directional();
        directional_pending_.clear();
      }
    }
    if (!core_.faulted() && p1_ && fix_ &&
      (p1_->get_publisher_count() > 1 || fix_->get_publisher_count() > 1 ||
      clock_->get_publisher_count() > 1))
    {
      core_.fault("multiple_localization_sources");
    }
    Status current = core_.status(clock_stamp_, qualified_delay, steady_ns(wall));
    const auto *sample = core_.latest();
    if (sample && !core_.faulted() &&
      (!advancing_clock() || arrival_age > 250ms ||
      p1_->get_publisher_count() == 0 || fix_->get_publisher_count() == 0))
    {
      current.state = State::degraded;
      current.reason = "clock_or_input_process_unavailable";
    }
    const bool usable = current.state == State::tracking || current.state == State::propagating;
    WireStatus status;
    status.header.stamp = rclcpp::Time(clock_stamp_, RCL_ROS_TIME);
    status.header.frame_id = "map";
    status.local_stamp = rclcpp::Time(sample ? sample->stamp : 0, RCL_ROS_TIME);
    status.correction_stamp = rclcpp::Time(core_.last_global(), RCL_ROS_TIME);
    status.state = static_cast<uint8_t>(current.state);
    status.reason = current.reason;
    status.fix_decision = last_decision_;
    status.localization_eligible = usable;
    status.motion_allowed = usable && enabled_ && !offline_;
    const double propagation_speed = std::strcmp(current.reason, "directional_propagating") == 0 ?
      std::min(.15, propagation_speed_) : propagation_speed_;
    status.localization_speed_ceiling_mps = usable ?
      (current.state == State::tracking ? tracking_speed_ : propagation_speed) : 0.;
    status.recommended_speed_mps = status.motion_allowed ? status.localization_speed_ceiling_mps : 0.;
    status.lease_ms = 250;
    status.local_age_s = sample ? elapsed(clock_stamp_, sample->stamp) : -1.;
    status.correction_age_s = current.correction_age;
    status.propagated_distance_m = current.distance;
    status.correction_input_age_s = global_input_age_s_;
    status.local_callback_ms = local_callback_ms_;
    status.local_published = local_published_;
    status.local_rejected = local_rejected_;
    status.global_applied = global_applied_;
    status.global_rejected = global_rejected_;
    state_->publish(status);

    if (wall - last_diag_wall_ < 1s) return;
    last_diag_wall_ = wall;
    diagnostic_msgs::msg::DiagnosticArray report;
    report.header = status.header;
    diagnostic_msgs::msg::DiagnosticStatus details;
    details.name = "culvert/continuous_localization";
    details.hardware_id = "P1/R3.4";
    details.level = core_.faulted() ? details.ERROR : (usable ? details.OK : details.WARN);
    details.message = status.reason;
    auto key = [&](const std::string &name, const std::string &value) {
      diagnostic_msgs::msg::KeyValue pair;
      pair.key = name;
      pair.value = value;
      details.values.push_back(pair);
    };
    key("covariance", "configured_uncalibrated");
    key("profile", profile_);
    key("allow_delayed_replay_p1", allow_delayed_replay_ ? "true" : "false");
    key("motion_allowed", status.motion_allowed ? "true" : "false");
    key("fix_decision", status.fix_decision);
    key("correction_age_s", std::to_string(status.correction_age_s));
    key("propagated_distance_m", std::to_string(status.propagated_distance_m));
    const auto residual = core_.anchor_residual();
    key("unapplied_translation_m", std::to_string(residual.metres));
    key("unapplied_rotation_rad", std::to_string(residual.radians));
    key("consensus_votes", std::to_string(core_.consensus_votes()));
    if (directional_input_) {
      key("directional_fix_decision", directional_decision_);
      key("directional_applied", std::to_string(directional_applied_));
      key("directional_rejected", std::to_string(directional_rejected_));
    }
    key("local_callback_ms", std::to_string(status.local_callback_ms));
    report.status.push_back(details);
    diag_->publish(report);
  }

  Continuous core_;
  ReplayLocalCadence replay_cadence_;
  Transform odom_from_world_ = Transform::Identity(), imu_from_base_, imu_from_lidar_, base_from_lidar_;
  bool offline_ = false, enabled_ = false, allow_delayed_replay_ = false;
  double max_global_age_, tracking_speed_, propagation_speed_, position_variance_, rotation_variance_;
  double velocity_variance_, angular_variance_, global_input_age_s_ = -1., local_callback_ms_ = -1.;
  int64_t clock_stamp_ = 0, global_after_ = 0;
  uint64_t local_published_ = 0, local_rejected_ = 0, global_applied_ = 0, global_rejected_ = 0;
  uint64_t directional_applied_ = 0, directional_rejected_ = 0;
  std::string last_decision_ = "waiting";
  std::string directional_decision_ = "waiting";
  std::string profile_;
  std::vector<std::string> reserved_{"map", "odom", "base_link", "imu", "livo_lidar"};
  std::optional<Gid> p1_writer_, global_writer_, clock_writer_, directional_writer_;
  std::deque<std::pair<int64_t, Transform>> pending_;
  std::deque<DirectionalFix> directional_pending_;
  Steady::time_point clock_wall_{}, last_local_wall_{}, last_diag_wall_{};
  rclcpp::Publisher<Odom>::SharedPtr odom_;
  rclcpp::Publisher<WireStatus>::SharedPtr state_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_;
  rclcpp::Publisher<TfBatch>::SharedPtr tf_output_, static_output_;
  rclcpp::Subscription<TfBatch>::SharedPtr tf_monitor_, static_monitor_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr live_clock_health_;
  rclcpp::Subscription<Odom>::SharedPtr p1_;
  rclcpp::Subscription<Fix>::SharedPtr fix_;
  rclcpp::Subscription<DirectionalMessage>::SharedPtr directional_input_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_;
};
}  // namespace culvert

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<culvert::ContinuousNode>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("culvert_continuous_localization"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
