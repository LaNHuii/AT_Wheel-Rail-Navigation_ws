// Use Nav2 control plugins, replacing only the Action leaves with scripted outcomes.
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include <iostream>
#include <vector>
using S = BT::NodeStatus;
int main()
{
  BT::BehaviorTreeFactory f;
  for (auto id : {"recovery_node", "pipeline_sequence", "rate_controller"}) {
    f.registerFromPlugin(std::string("libnav2_") + id + "_bt_node.so");
  }
  std::string events;
  int scenario=0;
  f.registerSimpleAction("ComputePathToPose", [&](BT::TreeNode & n) {
    const auto planner = n.getInput<std::string>("planner_id").value();
    events += planner=="GridBased" ? 'G' : 'N';
    return (scenario==0 || scenario==3 || (scenario==1 && planner=="NavFn") ||
        (scenario==4 && events.size()>3)) ? S::SUCCESS : S::FAILURE;
  }, {BT::InputPort<std::string>("planner_id"), BT::InputPort<std::string>("goal"),
      BT::OutputPort<std::string>("path")});
  f.registerSimpleAction("FollowPath", [&](BT::TreeNode &) {
    events += 'F';
    return scenario==3 ? S::FAILURE : S::SUCCESS;
  }, {BT::InputPort<std::string>("path"), BT::InputPort<std::string>("controller_id")});
  f.registerSimpleAction("Wait", [&](BT::TreeNode &) {
    events += 'W';
    return S::SUCCESS;
  }, {BT::InputPort<double>("wait_duration")});
  for (auto expected : {"GF","GNF","GNWGNWGN","GFWGFWGF","GNWGF"}) {
    events.clear();
    auto tree=f.createTreeFromFile(ament_index_cpp::get_package_share_directory("wr_task_manager")+
        "/behavior_trees/return_navigation.xml");
    S status=S::RUNNING;
    for(int i=0;i<20 && status==S::RUNNING;i++) status=tree.tickRoot();
    std::cout << scenario << " " << events << std::endl;
    if (events!=expected || status!=((scenario==2 || scenario==3)?S::FAILURE:S::SUCCESS)) return 1;
    scenario++;
  }
}
