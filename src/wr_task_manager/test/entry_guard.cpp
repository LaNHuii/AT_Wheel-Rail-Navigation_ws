#include "../src/entry_guard.hpp"
int main()
{
  using namespace wr_entry;
  Target t;
  Estimate e;
  Status s;
  for(auto * h:{&t.header,&s.header,&e.header}) {h->frame_id="base_link";h->stamp.sec=1;}
  t.tracking_state=Target::TRACKED;t.original_target=true;t.position.x=2.;
  s.target_valid=true;s.state=Status::FOLLOWING;s.binding_id=t.binding_id=1;
  e.confidence=.9;e.rail_spacing=.6;e.traversability=Estimate::PASSABLE;e.rail_direction.x=1.;
  auto valid=[&](){return coherent(s,t,e,1100000000LL);};
  if (!valid() || coherent(s,t,e,1400000000LL)) return 1;
  t.session_id=4;if(valid())return 2;
  s.session_id=4;t.binding_id=2;if(valid())return 3;
  t.binding_id=1;s.state=Status::OBSTACLE_HOLD;if(valid())return 4;
  s.state=Status::FOLLOWING;t.header.stamp.sec=0;if(valid())return 5;
  t.header.stamp.sec=1;e.confidence=NAN;if(valid())return 6;
  e.confidence=.8;e.rail_direction.x=-1.;if(valid())return 7;
  return 0;
}
