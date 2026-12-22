// 只观察 Gazebo 已求解的碰撞，不施力、不改姿态、也不以轮心距离推断接触。
#include <array>
#include <map>
#include <string>
#include <utility>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/Contact.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_msgs/msg/contacts_state.hpp>
#include <gazebo_ros/node.hpp>

namespace wr_gazebo
{
class SolverContacts : public gazebo::WorldPlugin
{
  using Frame = gazebo_msgs::msg::ContactsState;
  using Pair = gazebo_msgs::msg::ContactState;
  const std::array<std::string, 4> wheels_{{"front_left","front_right","rear_right","rear_left"}};
  gazebo_ros::Node::SharedPtr node_;
  gazebo::physics::WorldPtr world_;
  std::array<rclcpp::Publisher<Frame>::SharedPtr, 4> pubs_;
  std::array<std::map<std::pair<std::string, std::string>, Pair>, 4> window_;
  gazebo::common::Time last_;
  gazebo::event::ConnectionPtr connection_;

public:
  void Load(gazebo::physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    node_ = gazebo_ros::Node::Get(sdf);
    world_ = world;
    for (size_t i=0; i<wheels_.size(); ++i) {
      pubs_[i]=node_->create_publisher<Frame>("/sim/solver_contacts/"+wheels_[i],
                                            rclcpp::SensorDataQoS());
    }
    world_->Physics()->GetContactManager()->SetNeverDropContacts(true);
    connection_=gazebo::event::Events::ConnectWorldUpdateEnd([this](){Read();});
    RCLCPP_INFO(node_->get_logger(), "Reading wheel collision pairs from Gazebo ContactManager");
  }

private:
  void Read()
  {
    const auto now=world_->SimTime();
    if (now<last_) {
      for (auto & pairs:window_) {pairs.clear();}
      last_=now;
    }
    auto *manager=world_->Physics()->GetContactManager();
    for (unsigned i=0; i<manager->GetContactCount(); ++i) {
      auto *c=manager->GetContact(i);
      if (!c || c->count<=0 || !c->collision1 || !c->collision2) {continue;}
      auto *wheel=c->collision1, *other=c->collision2;
      if (wheel->GetScopedName().find("wheel_rail_chassis::")!=0) {std::swap(wheel,other);}
      if (wheel->GetScopedName().find("wheel_rail_chassis::")!=0 || !wheel->GetLink()) {continue;}
      const auto link=wheel->GetLink()->GetName();
      for (size_t j=0; j<wheels_.size(); ++j) {
        if (link!=wheels_[j]+"_wheel_link") {continue;}
        auto names=std::make_pair(wheel->GetScopedName(),other->GetScopedName());
        auto &pair=window_[j][names];
        pair.collision1_name=names.first;
        pair.collision2_name=names.second;
        // 每个 10 ms 窗口每种零件对仅保留最近的实际接触点。
        pair.depths.assign(1,c->depths[0]);
        pair.contact_positions.resize(1);
        pair.contact_normals.resize(1);
        auto &p=pair.contact_positions.front();
        auto &n=pair.contact_normals.front();
        p.x=c->positions[0].X(); p.y=c->positions[0].Y(); p.z=c->positions[0].Z();
        n.x=c->normals[0].X(); n.y=c->normals[0].Y(); n.z=c->normals[0].Z();
        break;
      }
    }
    if ((now-last_).Double()<.009999) {return;}
    last_=now;
    for (size_t j=0; j<wheels_.size(); ++j) {
      Frame frame;
      frame.header.frame_id="world";
      frame.header.stamp.sec=now.sec;
      frame.header.stamp.nanosec=now.nsec;
      for (auto &entry:window_[j]) {frame.states.emplace_back(std::move(entry.second));}
      window_[j].clear();
      pubs_[j]->publish(frame);
    }
  }
};
GZ_REGISTER_WORLD_PLUGIN(SolverContacts)
}  // namespace wr_gazebo
