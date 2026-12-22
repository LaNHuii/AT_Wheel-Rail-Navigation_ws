#pragma once
#include <cmath>
#include <cstdint>
#include "wr_interfaces/msg/person_follow_status.hpp"
#include "wr_interfaces/msg/rail_entry_estimate.hpp"
#include "wr_interfaces/msg/tracked_person.hpp"

namespace wr_entry
{
using Status = wr_interfaces::msg::PersonFollowStatus;
using Target = wr_interfaces::msg::TrackedPerson;
using Estimate = wr_interfaces::msg::RailEntryEstimate;

inline bool coherent(const Status & s, const Target & t, const Estimate & e, int64_t now_ns)
{
  for (const auto * h : {&s.header, &t.header, &e.header}) {
    const auto ts = static_cast<int64_t>(h->stamp.sec)*1000000000LL + h->stamp.nanosec;
    if (h->frame_id != "base_link" || ts <= 0 || h->stamp.nanosec >= 1000000000 ||
      now_ns < ts || now_ns-ts > 250000000LL) {return false;}
  }
  return s.target_valid && (s.state == Status::FOLLOWING || s.state == Status::TARGET_STATIONARY) &&
    s.binding_id != 0 && s.binding_id == t.binding_id && s.session_id == t.session_id &&
    s.tracker_id == t.tracker_id && t.original_target && t.tracking_state == Target::TRACKED &&
    std::isfinite(t.position.x) && std::isfinite(t.position.y) && t.position.x > 0. &&
    e.traversability == Estimate::PASSABLE && std::isfinite(e.confidence) &&
    e.confidence >= 0. && e.confidence <= 1. && std::isfinite(e.rail_spacing) && e.rail_spacing > 0. &&
    std::abs(std::hypot(e.rail_direction.x, e.rail_direction.y)-1.) < .01 && e.rail_direction.x > 0.;
}
}
