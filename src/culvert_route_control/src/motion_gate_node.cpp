#include <chrono>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include "culvert_livo_adapter/msg/localization_status.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "culvert_route_control/motion_gate.hpp"
#include "culvert_route_control/srv/set_motion.hpp"

namespace culvert_route_control {

using namespace std::chrono_literals;
using Twist = geometry_msgs::msg::Twist;
using Cloud = sensor_msgs::msg::PointCloud2;
using Loc = culvert_livo_adapter::msg::LocalizationStatus;
using Bool = std_msgs::msg::Bool;
using String = std_msgs::msg::String;
using SetMotion = culvert_route_control::srv::SetMotion;

class MotionGateNode : public rclcpp::Node {
public:
  MotionGateNode()
  : Node("culvert_route_motion_gate"),
    mode_(declare_parameter<std::string>("mode", "dry-run")),
    gate_(mode_ == "simulation") {
    if (mode_ != "simulation" && mode_ != "dry-run" && mode_ != "history") {
      throw std::invalid_argument("expected simulation, history or dry-run");
    }
    if (mode_ == "simulation") {
      safe_ = create_publisher<Twist>("/culvert_test/navigation/safe_cmd_vel", 1);
    }
    state_ = create_publisher<String>("/culvert/navigation/gate_state", 10);
    localization_ = create_subscription<Loc>(
      "/culvert/localization/status", 1, [this](const Loc & msg) {
        gate_.observe_localization({
          msg.state, msg.localization_eligible, msg.motion_allowed,
          msg.localization_speed_ceiling_mps, msg.recommended_speed_mps, msg.lease_ms}, steady_ms());
        loc_reason_ = msg.reason;
        publish_if_stopped();
      });
    command_ = create_subscription<Twist>(
      "/culvert_test/nav2/cmd_vel", 1, [this](const Twist & msg) {
        gate_.command(msg.linear.x, msg.angular.z, steady_ms());
        publish_if_stopped();
      });
    const auto cloud = declare_parameter<std::string>("cloud_topic", "/culvert/navigation/obstacles");
    cloud_ = create_subscription<Cloud>(
      cloud, rclcpp::SensorDataQoS().keep_last(1), [this](const Cloud & msg) {
        if (!msg.header.frame_id.empty() && msg.width != 0 && msg.height != 0 &&
          msg.point_step != 0 && !msg.data.empty())
        {
          const auto age_ns = get_clock()->now().nanoseconds() - rclcpp::Time(msg.header.stamp).nanoseconds();
          if (age_ns >= -100000000 && age_ns <= 500000000) gate_.observe_cloud(steady_ms());
        }
      });
    estop_ = flag("/culvert/navigation/estop", &MotionGate::set_estop);
    manual_ = flag("/culvert/navigation/manual_override", &MotionGate::set_manual);
    danger_ = flag("/culvert/navigation/obstacle_danger", &MotionGate::set_danger);
    request_ = create_service<SetMotion>(
      "/culvert/navigation/set_motion",
      [this](const std::shared_ptr<SetMotion::Request> request,
        std::shared_ptr<SetMotion::Response> response) {
        if (request->enable && mode_ == "simulation") {
          response->success = gate_.arm(request->direction, request->speed_mps, steady_ms());
          response->message = gate_.reason();
        } else if (request->enable) {
          response->success = false;
          response->message = "monitor_only";
        } else {
          if (gate_.armed()) gate_.stop("task_disabled");
          response->success = true;
          response->message = gate_.reason();
          publish_velocity({});
        }
        publish_state(steady_ms());
      });
    previous_ms_ = steady_ms();
    timer_ = create_wall_timer(20ms, [this] {
      const auto now = steady_ms();
      publish_velocity(gate_.tick(now, (now - previous_ms_) / 1000.0));
      previous_ms_ = now;
      if (++ticks_ % 5 == 0 || last_reason_ != gate_.reason()) publish_state(now);
    });
  }

private:
  static Milliseconds steady_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  rclcpp::Subscription<Bool>::SharedPtr flag(
    const std::string & topic, void (MotionGate::*setter)(bool)) {
    return create_subscription<Bool>(topic, 10, [this, setter](const Bool & msg) {
      (gate_.*setter)(msg.data);
      publish_if_stopped();
    });
  }

  void publish_if_stopped() {
    if (gate_.armed() || last_reason_ == gate_.reason()) return;
    publish_velocity({});
    publish_state(steady_ms());
  }

  void publish_velocity(Velocity value) {
    if (!safe_) return;
    Twist msg;
    msg.linear.x = value.v;
    msg.angular.z = value.w;
    safe_->publish(msg);
  }

  void publish_state(Milliseconds now) {
    last_reason_ = gate_.reason();
    const auto inhibit = gate_.inhibit(now);
    const auto velocity = gate_.output();
    const auto & loc = gate_.localization();
    std::ostringstream data;
    data << std::boolalpha << "{\"armed\":" << gate_.armed()
         << ",\"ready\":" << (mode_ == "simulation" && inhibit.empty())
         << ",\"reason\":" << std::quoted(last_reason_)
         << ",\"inhibit\":" << std::quoted(inhibit)
         << ",\"state\":" << static_cast<int>(loc.state)
         << ",\"localization_reason\":" << std::quoted(loc_reason_)
         << ",\"motion_allowed\":" << loc.motion_allowed
         << ",\"recommended_speed_mps\":" << (std::isfinite(loc.recommended_speed) ? loc.recommended_speed : 0.0)
         << ",\"speed_ceiling_mps\":" << gate_.ceiling()
         << ",\"v\":" << velocity.v << ",\"w\":" << velocity.w << "}";
    String msg;
    msg.data = data.str();
    state_->publish(msg);
  }

  std::string mode_, loc_reason_, last_reason_;
  MotionGate gate_;
  Milliseconds previous_ms_{};
  uint64_t ticks_{};
  rclcpp::Publisher<Twist>::SharedPtr safe_;
  rclcpp::Publisher<String>::SharedPtr state_;
  rclcpp::Subscription<Twist>::SharedPtr command_;
  rclcpp::Subscription<Loc>::SharedPtr localization_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_;
  rclcpp::Subscription<Bool>::SharedPtr estop_, manual_, danger_;
  rclcpp::Service<SetMotion>::SharedPtr request_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace culvert_route_control

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<culvert_route_control::MotionGateNode>());
  rclcpp::shutdown();
}
