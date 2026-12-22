// Single-process, private namespace. No hardware transport and no Nav2 robot driver.
#define main wr_manager_standalone
#include "../src/task_manager_node.cpp"
#undef main
#define main wr_arbiter_standalone
#include "../../wr_chassis_gateway/src/cmd_vel_arbiter_node.cpp"
#undef main
#include <iostream>
#include <thread>

using Chassis=wr_interfaces::msg::ChassisState;
using Localization=wr_interfaces::msg::GlobalLocalizationStatus;
using Status=wr_interfaces::msg::ReturnHomeStatus;
using Rail=wr_interfaces::action::ExecuteRailTransition;
using Nav=nav2_msgs::action::NavigateToPose;
using Bool=std_msgs::msg::Bool;
using Pose=geometry_msgs::msg::PoseStamped;
using Twist=geometry_msgs::msg::Twist;
template<class A> using Handle=rclcpp_action::ServerGoalHandle<A>;

int check(const std::string &scenario){
  auto test=std::make_shared<rclcpp::Node>("test_return");
  auto arbiter=std::make_shared<wr_chassis_gateway::CmdVelArbiterNode>();
  auto manager=std::make_shared<TaskManagerNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(test);executor.add_node(arbiter);executor.add_node(manager);
  auto chassis=test->create_publisher<Chassis>("chassis_state",10);
  auto loc=test->create_publisher<Localization>("global_localization_status",10);
  auto home=test->create_publisher<Pose>("home_pose",rclcpp::QoS(1).transient_local());
  auto request=test->create_publisher<Bool>("return_home_request",10);
  auto cmd=test->create_publisher<Twist>("cmd_vel_navigation",10);
  bool arrived=false,failed=false,started=false,reverse=false,wrong=false,nonzero=false;
  double current=0;
  using Clock = std::chrono::steady_clock;
  Clock::time_point injected{};
  double zero_ms=-1.;
  bool restarted=false;
  int goals=0,cancels=0;
  auto status=test->create_subscription<Status>("return_home_status",10,[&](Status::SharedPtr m){
      arrived|=m->state==Status::ARRIVED;failed|=m->state==Status::FAILED;
      started|=m->state==Status::NAVIGATING;
    });
  auto velocity=test->create_subscription<Twist>("cmd_vel_selected",10,[&](Twist::SharedPtr m){
      current=m->linear.x; nonzero|=current!=0.;
      if(injected!=Clock::time_point{} && nonzero){
        if(current==0. && zero_ms<0.)
          zero_ms=std::chrono::duration<double,std::milli>(Clock::now()-injected).count();
        if(current!=0. && zero_ms>=0.) restarted=true;
      }
    });
  std::shared_ptr<Handle<Nav>> ng;
  std::shared_ptr<Handle<Rail>> rg;
  auto nav=rclcpp_action::create_server<Nav>(test,"navigate_to_pose",
    [&](const rclcpp_action::GoalUUID &,std::shared_ptr<const Nav::Goal> g){
      goals++;
      wrong|=g->behavior_tree!=ament_index_cpp::get_package_share_directory("wr_task_manager") +
        "/behavior_trees/return_navigation.xml";
      wrong|=g->pose.header.frame_id!="map" || g->pose.pose.position.x!=2.;
      return scenario=="reject"?rclcpp_action::GoalResponse::REJECT:rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },[&](std::shared_ptr<Handle<Nav>>){cancels++;return rclcpp_action::CancelResponse::ACCEPT;},
    [&](std::shared_ptr<Handle<Nav>> h){ng=h;});
  auto rail=rclcpp_action::create_server<Rail>(test,"execute_rail_transition",
    [&](const rclcpp_action::GoalUUID &,std::shared_ptr<const Rail::Goal> g){
      reverse=g->operation==Rail::Goal::EXIT_REVERSE;
      wrong|=!reverse;
      return scenario=="rail_reject"?rclcpp_action::GoalResponse::REJECT:rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },[](std::shared_ptr<Handle<Rail>>){return rclcpp_action::CancelResponse::ACCEPT;},
    [&](std::shared_ptr<Handle<Rail>> h){rg=h;});
  Chassis ch;ch.enabled=true;ch.motor_power_ready=true;ch.active_control_source=Chassis::SOURCE_AUTONOMOUS;
  ch.active_mode=scenario.find("rail")==0?Chassis::MODE_ON_RAIL:Chassis::MODE_FREE_SURFACE;
  Localization l;l.header.frame_id="map";l.localized=true;l.map_loaded=true;
  Pose target;target.header.frame_id="map";target.pose.position.x=2.;target.pose.orientation.w=1.;
  for(int tick=0;tick<180;tick++){
    if(tick==75)injected=Clock::now();
    if(tick==75 && scenario=="manual")ch.active_control_source=Chassis::SOURCE_MANUAL;
    if(tick==75 && scenario=="fault")ch.physical_estop=true;
    if(tick==75 && scenario=="lost")l.localized=false;
    if(tick==75 && scenario=="cancel"){Bool no;request->publish(no);}
    ch.header.stamp=test->now();l.header.stamp=test->now();
    if(tick>=75 && scenario=="delayed")l.header.stamp=test->now()-rclcpp::Duration::from_seconds(1.);
    if(tick<75 || tick>=140 || scenario!="stale")loc->publish(l);
    if(tick>=140 && scenario=="stale"){
      Twist stale_command;stale_command.linear.x=.08;cmd->publish(stale_command);
    }
    if(tick<75 || scenario!="chassis_timeout")chassis->publish(ch);
    target.header.stamp=test->now();
    if (scenario=="old_home")target.header.stamp=test->now()-rclcpp::Duration::from_seconds(5.);
    if (scenario=="changed_home" && tick==75)target.pose.position.x=3.;
    if(scenario!="no_home")home->publish(target);
    if(tick==25 || (tick==60 && scenario=="repeat")){Bool yes;yes.data=true;request->publish(yes);}
    if(rg && tick>=45 && rg->is_active()){
      auto r=std::make_shared<Rail::Result>();r->success=scenario!="rail_failed";
      r->final_mode=Chassis::MODE_FREE_SURFACE;
      if(scenario!="rail_wait")ch.active_mode=Chassis::MODE_FREE_SURFACE;
      rg->succeed(r);rg.reset();
    }
    if(ng && ng->is_active()){
      if(ng->is_canceling()){ng->canceled(std::make_shared<Nav::Result>());ng.reset();}
      else if(tick>=99 && (scenario=="normal"||scenario=="rail"||scenario=="repeat")){
        ng->succeed(std::make_shared<Nav::Result>());ng.reset();
      }else{Twist msg;msg.linear.x=.08;cmd->publish(msg);}
    }
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
    if(tick>110 && scenario!="stale" && (failed||arrived)&&!ng)break;
  }
  bool ok=!wrong && current==0.;
  if(scenario=="normal"||scenario=="repeat"||scenario=="rail")
    ok&=arrived && !failed && started && nonzero && goals==1 && (scenario!="rail"||reverse);
  else if(scenario=="rail_wait")ok&=reverse && goals==0 && !nonzero;
  else if(scenario=="rail_reject"||scenario=="rail_failed")ok&=reverse && goals==0 && failed && !nonzero;
  else if(scenario=="no_home"||scenario=="old_home"||scenario=="reject")ok&=failed && !nonzero && goals==(scenario=="reject");
  else ok&=zero_ms>=0 && zero_ms<500 && !restarted && started && nonzero && !arrived && goals==1 && cancels>=1 && (failed||scenario=="cancel");
  std::cout<<"CHECK "<<scenario<<" "<<(ok?"PASS":"FAIL")<<" goals="<<goals<<" cancels="<<cancels
           <<" reverse="<<reverse<<" motion="<<nonzero<<" arrived="<<arrived<<" failed="<<failed
           <<" zero_ms="<<zero_ms<<" restarted="<<restarted<<" final_vx="<<current<<std::endl;
  executor.remove_node(manager);manager.reset();
  return ok?0:1;
}

int main(int argc,char **argv){
  if(argc!=2)return 2;
  std::string ns="__ns:=/wr_return_test_"+std::to_string(getpid());
  const char *args[]={"wr_return_test","--ros-args","-r",ns.c_str()};
  rclcpp::init(4,args);
  int rc=check(argv[1]);rclcpp::shutdown();return rc;
}
