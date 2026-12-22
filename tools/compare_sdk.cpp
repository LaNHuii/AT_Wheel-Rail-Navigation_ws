// 仅编译到离线核对程序，不打开 CAN，不启用驱动。
#include "wheel_rail/protocol.hpp"
#include "wr_chassis_gateway/can_protocol.hpp"
#include <algorithm>
#include <iostream>
#include <stdexcept>
namespace a = wr_chassis_gateway::can_protocol;
namespace b = wheel_rail::protocol;
template<class A, class B> void check(A local, B remote) {
  auto f = a::encode(local);
  auto r = b::encode(remote);
  if (!r || !r.frame.fd || !r.frame.bitrate_switch || f.length != r.frame.size ||
      f.id != r.frame.id || f.data != r.frame.data || !b::decode(r.frame))
    throw std::runtime_error("SDK outbound mismatch " + std::to_string(f.id));
  std::cout << "0x" << std::hex << f.id << std::dec << " " << int(f.length) << " bytes match\n";
}
int main() {
  check(a::ChassisCommand{7,88,.1f,-.03f,.08f,150},b::VelocityCommand{{7},.1f,-.03f,.08f,150,88});
  for (auto mask : {3,15}) {
    a::SteeringTaskCommand t;
    t.frame_sequence=8; t.task_sequence=43; t.session_id=88; t.action=1;
    t.module_mask=mask; t.max_angle=.785398f; t.angular_speed=.17453f; t.timeout=12;
    check(t,b::SteeringTaskCommand{{8},43,b::Action::probe,(uint8_t)mask,.785398f,.17453f,12,88});
  }
  a::ControlCommand c;
  c.frame_sequence=9; c.requested_control_source=2; c.requested_mode=1; c.enable=true; c.session_id=88;
  check(c,b::ControlCommand{{9},b::ControlSource::autonomous,b::Mode::entry,true,false,false,88});
  check(a::TimeSyncRequest{10,12345678000ULL},b::TimeSyncRequest{{10},12345678000ULL});
}
