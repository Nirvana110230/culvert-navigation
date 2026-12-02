#include <limits>
#include <stdexcept>
#include "culvert_route_control/motion_gate.hpp"

using namespace culvert_route_control;
void check(bool valid, const char * reason) {
  if (!valid) throw std::runtime_error(reason);
}

int main() {
  MotionGate gate(true);
  check(!gate.arm(1, .25, 0), "default deny");
  gate.observe_cloud(10);
  gate.observe_localization({1, true, false, .25, 0., 250}, 10);
  check(gate.arm(1, .25, 12), "virtual eligibility");
  gate.command(.25, .5, 15);
  check(gate.tick(35, .02).v > 0, "normal acceleration");
  gate.observe_localization({2, true, false, .15, 0., 250}, 70);
  check(gate.tick(88, .5).v <= .15, "propagation cap");
  check(gate.tick(320, .02).v == 0 && !gate.armed(), "inclusive lease timeout");
  gate.observe_cloud(325);
  gate.observe_localization({1, true, false, .25, 0., 250}, 325);
  check(gate.tick(330, .02).v == 0, "no automatic resume");
  check(gate.arm(-1, .2, 350), "explicit reverse");
  gate.command(-.2, -.2, 351);
  check(gate.tick(370, .02).v < 0, "reverse sign");
  gate.set_estop(true);
  check(gate.tick(371, .02).v == 0 && !gate.armed(), "estop immediate");
  gate.set_estop(false);
  check(gate.arm(-1, .2, 372), "explicit estop release");
  gate.command(.2, .2, 373);
  check(gate.tick(374, .02).v == 0 && !gate.armed(), "incorrect direction");
  gate.observe_cloud(900);
  gate.observe_localization({1, true, false, .25, 0., 250}, 900);
  check(gate.arm(1, .2, 900), "restart");
  gate.command(.2, 0., 900);
  gate.observe_cloud(1250);
  gate.observe_localization({1, true, false, .25, 0., 250}, 1250);
  check(!gate.tick(1250, .02).v && gate.reason() == "cmd_timeout", "command timeout");
  check(gate.arm(1, .2, 1250), "explicit rearm");
  gate.observe_localization({4, false, false, 0., 0., 250}, 1260);
  check(gate.tick(1260, .02).v == 0 && !gate.armed(), "lost latch");
  MotionGate live(false);
  live.observe_cloud(10);
  live.observe_localization({1, true, false, .25, 0., 250}, 10);
  check(!live.arm(1, .25, 12), "virtual eligibility cannot drive real gate");
  live.observe_localization({1, true, true, .25, .15, 250}, 20);
  check(live.arm(1, .25, 21), "formal motion fields");
  live.command(std::numeric_limits<double>::infinity(), 0., 22);
  check(!live.armed(), "reject non-finite command");
}
