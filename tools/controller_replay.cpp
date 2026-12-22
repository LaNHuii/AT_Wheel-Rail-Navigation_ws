// Isolated, in-process Nav2 controller replay; no Twist publisher or chassis connection.
#include <nav2_core/controller.hpp>
#include <nav2_controller/plugins/simple_goal_checker.hpp>
#include <pluginlib/class_loader.hpp>
#include <wr_swerve_controller/swerve_kinematics.hpp>
#include <fstream>
#include <cmath>
#include <algorithm>
#include <iostream>
using K = wr_swerve_controller::SwerveKinematics;
using Pose = geometry_msgs::msg::PoseStamped;
void orient(Pose &p,double a) {
  p.pose.orientation.z=sin(a/2); p.pose.orientation.w=cos(a/2);
}
int run(char **argv) {
  auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server");
  node->declare_parameter("controller_frequency",20.);
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("plugins",std::vector<std::string>{"inflation_layer"}),
    rclcpp::Parameter("global_frame","map"),rclcpp::Parameter("resolution",0.1),
    rclcpp::Parameter("footprint","[[0.46,0.40],[0.46,-0.40],[-0.46,-0.40],[-0.46,0.40]]")});
  auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>(opts);
  if(cm->on_configure(cm->get_current_state())!=nav2_util::CallbackReturn::SUCCESS)
    throw std::runtime_error("costmap setup");
  auto map=cm->getCostmap();
  std::ifstream input(argv[2]);
  int w,h,n; double x0,y0;
  if(!(input>>w>>h>>x0>>y0>>n)||n<2||w<50||h<50) throw std::runtime_error("bad input");
  constexpr int side=50;
  cm->getLayeredCostmap()->resizeMap(side,side,.1,x0,y0);
  std::vector<unsigned char> full(w*h);
  nav_msgs::msg::Path path; path.header.frame_id="map";
  for(int i=0;i<n;i++) {
    Pose p; p.header=path.header; double a;
    input>>p.pose.position.x>>p.pose.position.y>>a; orient(p,a); path.poses.push_back(p);
  }
  input.get();
  if(!input.read(reinterpret_cast<char*>(full.data()),w*h)) throw std::runtime_error("short grid");
  auto tf=cm->getTfBuffer();
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core","nav2_core::Controller");
  std::string id=argv[1];
  auto ctrl=loader.createSharedInstance(id=="DWB"?"dwb_core::DWBLocalPlanner":"nav2_mppi_controller::MPPIController");
  nav2_controller::SimpleGoalChecker checker;
  checker.initialize(node,"general_goal_checker",cm);
  ctrl->configure(node,id,tf,cm);
  ctrl->activate();
  Pose pose=path.poses.front();
  geometry_msgs::msg::Twist vel;
  ctrl->setPlan(path);
  double yaw=2*atan2(pose.pose.orientation.z,pose.pose.orientation.w);
  K::Locations loc{{{.355,.335},{.355,-.335},{-.355,-.335},{-.355,.335}}};
  K kin(loc,.0935,2.88,20.);
  K::SteeringAngles angles{};
  std::ofstream log(argv[3]);
  log<<"step,x,y,yaw,vx,vy,wz,max_steer_step,max_wheel_rad_s,actual_vx,actual_vy,actual_wz,steer_error\n";
  std::string status="timeout";
  int steps=std::stoi(argv[4]);
  double max_step=std::stod(argv[5])*.05;
  if (!(max_step>0)) throw std::runtime_error("invalid steering rate");
  for(int k=0;k<=steps;k++){
    auto &p=pose.pose.position;
    int ix=std::clamp(int((p.x-x0)*10)-side/2,0,w-side);
    int iy=std::clamp(int((p.y-y0)*10)-side/2,0,h-side);
    map->updateOrigin(x0+ix*.1,y0+iy*.1);
    ix=std::lround((map->getOriginX()-x0)*10);
    iy=std::lround((map->getOriginY()-y0)*10);
    for(int row=0;row<side;++row)
      std::copy_n(full.data()+w*(iy+row)+ix,side,map->getCharMap()+side*row);
    pose.header.stamp=node->now();
    geometry_msgs::msg::TransformStamped tr;
    tr.header=pose.header;tr.child_frame_id="base_link";
    tr.transform.translation.x=p.x;tr.transform.translation.y=p.y;tr.transform.rotation=pose.pose.orientation;
    tf->setTransform(tr,"replay",true);
    bool reached=checker.isGoalReached(pose.pose,path.poses.back().pose,vel);
    geometry_msgs::msg::Twist cmd;
    try {
      if(!reached) cmd=ctrl->computeVelocityCommands(pose,vel,&checker).twist;
    } catch(const std::exception &e){std::cerr<<e.what()<<std::endl;status="failed";break;}
    auto limit=[](double c,double v,double lo,double hi,double dv){
      if(!std::isfinite(c)) throw std::runtime_error("invalid command");
      return std::clamp(std::clamp(c,lo,hi),v-dv,v+dv);
    };
    double vx=limit(cmd.linear.x,vel.linear.x,-.05,.20,.015);
    double vy=limit(cmd.linear.y,vel.linear.y,-.10,.10,.015);
    double wz=limit(cmd.angular.z,vel.angular.z,-.40,.40,.03);
    auto modules=kin.calculate(vx,vy,wz,angles);
    double sx=0,sy=0,sw=0,den=0,steer=0,wheel=0,error=0;
    for(int j=0;j<4;j++){
      auto &m=modules[j];
      double change=std::clamp(m.steering_angle-angles[j],-max_step,max_step);
      steer=std::max(steer,std::abs(change));
      wheel=std::max(wheel,std::abs(m.wheel_angular_velocity));
      angles[j]+=change;
      error=std::max(error,std::abs(m.steering_angle-angles[j]));
      // Project the requested rolling velocity onto the actual steering direction.
      m.wheel_angular_velocity*=std::max(0.,cos(m.steering_angle-angles[j]));
      double u=.0935*m.wheel_angular_velocity*cos(angles[j]);
      double v=.0935*m.wheel_angular_velocity*sin(angles[j]);
      sx+=u;sy+=v;sw+=loc[j].x*v-loc[j].y*u;den+=loc[j].x*loc[j].x+loc[j].y*loc[j].y;
    }
    vel.linear.x=sx/4;vel.linear.y=sy/4;vel.angular.z=sw/den;
    log<<k<<','<<p.x<<','<<p.y<<','<<yaw<<','<<vx<<','<<vy<<','<<wz<<','<<steer<<','<<wheel<<','<<vel.linear.x<<','<<vel.linear.y<<','<<vel.angular.z<<','<<error<<'\n';
    if(reached && wheel<1e-6){status="stopped";break;}
    p.x+=.05*(cos(yaw)*vel.linear.x-sin(yaw)*vel.linear.y);
    p.y+=.05*(sin(yaw)*vel.linear.x+cos(yaw)*vel.linear.y);
    yaw+=.05*vel.angular.z;orient(pose,yaw);
  }
  log.close();
  std::cout<<"RESULT "<<status<<std::endl;
  ctrl->deactivate();ctrl->cleanup();ctrl.reset();cm->on_cleanup(cm->get_current_state());
  return status=="stopped"?0:2;
}
int main(int argc,char **argv){
  if(argc<6) return 1;
  rclcpp::init(argc,argv);
  int result=1;
  try{result=run(argv);}catch(const std::exception &e){std::cerr<<"exception: "<<e.what()<<std::endl;}
  rclcpp::shutdown();return result;
}
