// Deterministic replay of observed ROS input times into the continuous-localization core.
// ROS executors, transport queues and thread interference are covered by the board replay.
#include "culvert_livo_adapter/continuous.hpp"

#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace
{
using namespace culvert;
constexpr int64_t watchdog_ns = 250000000;
constexpr int64_t heartbeat_ns = 50000000;
constexpr int64_t max_fix_age_ns = 1100000000;
constexpr int64_t max_future_ns = 100000000;

Transform read_pose(const std::array<std::string, 20> &row)
{
  const auto xyz = Vector(std::stod(row[4]), std::stod(row[5]), std::stod(row[6]));
  const auto q = Quaternion(std::stod(row[10]), std::stod(row[7]), std::stod(row[8]), std::stod(row[9]));
  const auto pose = transform(xyz, q);
  if (!pose) throw std::runtime_error("invalid recorded transform");
  return *pose;
}

Transform read_extrinsic(std::istream &input)
{
  Vector p;
  double x, y, z, w;
  if (!(input >> p.x() >> p.y() >> p.z() >> x >> y >> z >> w)) {
    throw std::runtime_error("missing replay extrinsic");
  }
  const auto result = transform(p, Quaternion(w, x, y, z));
  if (!result) throw std::runtime_error("invalid replay extrinsic");
  return *result;
}

struct Screen
{
  Continuous core;
  ReplayLocalCadence cadence;
  Transform odom_from_world = Transform::Identity();
  Transform imu_from_base = Transform::Identity();
  Transform base_from_lidar = Transform::Identity();
  std::deque<std::pair<int64_t, Transform>> pending;
  int64_t now = 0, last_clock_wall = 0, last_local_wall = 0, next_heartbeat = 0, wall = 0;
  bool delayed = false, use_directional = false, drop_legacy_axis = false;
  std::string decision = "waiting", direction_decision = "unused";
  int full_applied = 0, directional_applied = 0, rejected_local = 0;

  bool advancing() const
  {
    return now > 0 && wall - last_clock_wall <= watchdog_ns;
  }

  Status status() const
  {
    const bool healthy = delayed && cadence.healthy(wall - last_local_wall);
#ifdef CULVERT_DIRECTIONAL_SCREEN
    auto result = core.status(now, healthy, wall);
#else
    auto result = core.status(now, healthy);
#endif
    if (core.latest() && !core.faulted() && (!advancing() || wall-last_local_wall > watchdog_ns)) {
      result.state = State::degraded;
      result.reason = "clock_or_input_process_unavailable";
    }
    return result;
  }

  static bool eligible(const Status &s)
  {
    return s.state == State::tracking || s.state == State::propagating;
  }

  void emit(std::ostream &out) const
  {
    const auto state = status();
    out << wall << ',' << now << ',' << (core.latest() ? core.latest()->stamp : 0) << ','
        << core.last_global() << ',' << static_cast<int>(state.state) << ',' << eligible(state)
        << ',' << state.reason << ',' << decision << ',' << direction_decision << ',' << full_applied
        << ',' << directional_applied << ',' << rejected_local << ',' << state.correction_age
        << ',' << state.distance << '\n';
  }

  void process_pending()
  {
    while (!pending.empty()) {
      const auto &[stamp, transform] = pending.front();
      const auto before = core.last_global();
      if (now - stamp > max_fix_age_ns) {
        decision = "expired_waiting_for_local";
      } else {
#ifdef CULVERT_DIRECTIONAL_SCREEN
        decision = core.correct(stamp, transform, now, wall);
#else
        decision = core.correct(stamp, transform, now);
#endif
      }
      if (decision == "await_local_bracket") break;
      full_applied += before != core.last_global();
      pending.pop_front();
    }
  }

  void record_pose(std::ostream &poses) const
  {
    if (!core.latest()->twist || !core.anchor()) return;
    const auto pose = *core.anchor() * core.latest()->pose * base_from_lidar;
    const auto p = pose.translation();
    const Quaternion q(pose.linear());
    const auto state = status();
    poses << core.latest()->stamp << ',' << wall << ',' << eligible(state) << ','
          << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.x() << ',' << q.y() << ','
          << q.z() << ',' << q.w() << '\n';
  }

  void local(const std::array<std::string, 20> &row, int64_t stamp, std::ostream &poses)
  {
    if (!advancing() || core.faulted()) return;
    const auto previous = core.latest() ? core.latest()->stamp : 0;
    if (previous && previous-stamp > watchdog_ns) {
      core.fault("p1_source_epoch_changed");
      return;
    }
    if (check_stamp(stamp, previous, now,
        delayed ? ReplayLocalCadence::max_input_age_ns : watchdog_ns, max_future_ns) != TimeStatus::valid)
    {
      ++rejected_local;
      if (delayed) cadence.reset();
      return;
    }
    const Transform pose = odom_from_world * read_pose(row) * imu_from_base;
#ifdef CULVERT_DIRECTIONAL_SCREEN
    const auto accepted = core.local(stamp, pose, now, wall);
#else
    const auto accepted = core.local(stamp, pose);
#endif
    if (!accepted) {
      ++rejected_local;
      return;
    }
    if (delayed && previous > 0) {
      cadence.observe(stamp-previous, wall-last_local_wall, core.latest()->twist.has_value());
    }
    last_local_wall = wall;
    process_pending();
    record_pose(poses);
  }

  void full(const std::array<std::string, 20> &row, int64_t stamp)
  {
    if (!advancing() || core.faulted()) return;
    if (drop_legacy_axis && row[19] == "1") {
      decision = "legacy_axis_filtered";
      return;
    }
    if (check_stamp(stamp, 0, now, max_fix_age_ns, max_future_ns) != TimeStatus::valid) {
      decision = "global_frame_pose_or_stamp_invalid";
      return;
    }
    if (pending.size() >= 16) pending.pop_front();
    const auto position = std::upper_bound(pending.begin(), pending.end(), stamp,
      [](int64_t time, const auto &entry) { return time < entry.first; });
    pending.insert(position, {stamp, read_pose(row) * base_from_lidar.inverse()});
    process_pending();
  }

  void directional(const std::array<std::string, 20> &row, int64_t stamp)
  {
#ifdef CULVERT_DIRECTIONAL_SCREEN
    if (!use_directional || !advancing() || core.faulted()) return;
    const Vector axis(std::stod(row[11]), std::stod(row[12]), std::stod(row[13]));
    const DirectionalFix fix{stamp, std::stoll(row[14]), std::stoll(row[15]), read_pose(row),
        axis, std::stod(row[16])};
    direction_decision = core.correct_directional(fix, base_from_lidar, now, wall);
    directional_applied += direction_decision == "directional_accepted";
#else
    (void)row;
    (void)stamp;
#endif
  }
};
}

int main(int argc, char **argv)
{
  try {
    if (argc != 6) throw std::runtime_error("usage: screen EVENTS CALIB MODE STATES POSES");
    std::ifstream input(argv[1]), calibration(argv[2]);
    std::ofstream states(argv[4]), poses(argv[5]);
    if (!input || !calibration || !states || !poses) throw std::runtime_error("file open failed");

    Screen screen;
    const std::string mode = argv[3];
    if (mode != "default" && mode != "delayed" && mode != "directional" && mode != "drop-legacy-axis") {
      throw std::runtime_error("unknown replay mode");
    }
    screen.delayed = mode != "default";
    screen.use_directional = mode == "directional";
    screen.drop_legacy_axis = mode == "drop-legacy-axis";
#ifndef CULVERT_DIRECTIONAL_SCREEN
    if (screen.use_directional) throw std::runtime_error("build with the directional core for this mode");
#endif
    Vector gravity;
    if (!(calibration >> gravity.x() >> gravity.y() >> gravity.z()) ||
      !gravity.allFinite() || gravity.norm() < 8. || gravity.norm() > 11.) {
      throw std::runtime_error("invalid replay gravity");
    }
    screen.odom_from_world.linear() = Quaternion::FromTwoVectors(gravity, -Vector::UnitZ()).toRotationMatrix();
    screen.imu_from_base = read_extrinsic(calibration);
    screen.base_from_lidar = screen.imu_from_base.inverse() * read_extrinsic(calibration);

    states << "mono_ns,clock_ns,local_ns,full_anchor_stamp_ns,state,eligible,reason,decision,"
      "direction_decision,full_applied,directional_applied,rejected_local,full_age_s,full_distance_m\n";
    poses << std::setprecision(17) << "stamp_ns,mono_ns,eligible,x,y,z,qx,qy,qz,qw\n";
    std::string line;
    if (!std::getline(input, line) || line.find("mono_ns,kind,stamp_ns,clock_ns,") != 0) {
      throw std::runtime_error("invalid recorded event header");
    }
    while (std::getline(input, line)) {
      std::istringstream fields(line);
      std::array<std::string, 20> row{};
      for (auto &part : row) std::getline(fields, part, ',');
      const auto event_wall = std::stoll(row[0]);
      const auto stamp = std::stoll(row[2]);
      if (event_wall < screen.wall) throw std::runtime_error("recorded arrival reversed");
      if (!screen.next_heartbeat) screen.next_heartbeat = event_wall;
      while (screen.next_heartbeat < event_wall) {
        screen.wall = screen.next_heartbeat;
        screen.emit(states);
        screen.next_heartbeat += heartbeat_ns;
      }
      screen.wall = event_wall;
      if (row[1] == "clock") {
        if (stamp < screen.now) screen.core.fault("measurement_clock_epoch_changed");
        if (stamp > screen.now) {
          screen.now = stamp;
          screen.last_clock_wall = event_wall;
        }
      } else {
        if (row[1] == "local") screen.local(row, stamp, poses);
        else if (row[1] == "full") screen.full(row, stamp);
        else if (row[1] == "directional") {
          if (!screen.use_directional) continue;
          screen.directional(row, stamp);
        } else {
          throw std::runtime_error("unknown recorded event kind");
        }
        screen.emit(states);
      }
      if (screen.next_heartbeat == event_wall) {
        screen.emit(states);
        screen.next_heartbeat += heartbeat_ns;
      }
    }
    return screen.now > 0 && input.eof() && states && poses ? 0 : 1;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
