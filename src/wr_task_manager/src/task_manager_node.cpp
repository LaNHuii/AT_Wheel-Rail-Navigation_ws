// 文件用途：轮轨人物跟随任务的顶层行为树编排。
// 该节点在人物跟随与进/离轨 Action 之间切换运动权，并将遥控接管
// 与显式自动重新授权作为最高级安全条件。
// 调车参数：desired_gap、entry_confidence、person_beyond_entry、
// transition_timeout 和 tick_rate，由 launch/task_manager.launch.py 或 ROS 参数覆盖。

#include "entry_guard.hpp"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "wr_interfaces/action/execute_rail_transition.hpp"
#include "wr_interfaces/action/follow_person.hpp"
#include "wr_interfaces/msg/chassis_control_command.hpp"
#include "wr_interfaces/msg/chassis_state.hpp"
#include "wr_interfaces/msg/global_localization_status.hpp"
#include "wr_interfaces/msg/rail_engagement_state.hpp"
#include "wr_interfaces/msg/rail_entry_estimate.hpp"
#include "wr_interfaces/msg/return_home_status.hpp"
#include "wr_interfaces/msg/tracked_person.hpp"
#include "wr_interfaces/srv/set_motion_source.hpp"

using namespace std::chrono_literals;

class TaskManagerNode;

class TransitionRequested : public BT::ConditionNode
{
public:
  TransitionRequested(const std::string & name, const BT::NodeConfiguration & config,
    TaskManagerNode * manager)
  : BT::ConditionNode(name, config), manager_(manager) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override;

private:
  TaskManagerNode * manager_;
};

class AutonomyEnabled : public BT::ConditionNode
{
public:
  AutonomyEnabled(const std::string & name, const BT::NodeConfiguration & config,
    TaskManagerNode * manager)
  : BT::ConditionNode(name, config), manager_(manager) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override;

private:
  TaskManagerNode * manager_;
};

class ReturnHomeRequested : public BT::ConditionNode
{
public:
  ReturnHomeRequested(const std::string & name, const BT::NodeConfiguration & config,
    TaskManagerNode * manager)
  : BT::ConditionNode(name, config), manager_(manager) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override;

private:
  TaskManagerNode * manager_;
};

class PrepareReturnSurface : public BT::StatefulActionNode
{
public:
  PrepareReturnSurface(const std::string & name, const BT::NodeConfiguration & config,
    TaskManagerNode * manager)
  : BT::StatefulActionNode(name, config), manager_(manager) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  TaskManagerNode * manager_;
  bool owns_transition_{false};
};

class RunReturnHome : public BT::StatefulActionNode
{
public:
  RunReturnHome(const std::string & name, const BT::NodeConfiguration & config,
    TaskManagerNode * manager)
  : BT::StatefulActionNode(name, config), manager_(manager) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  TaskManagerNode * manager_;
};

class RunPersonFollow : public BT::StatefulActionNode
{
public:
  RunPersonFollow(const std::string & name, const BT::NodeConfiguration & config,
    TaskManagerNode * manager)
  : BT::StatefulActionNode(name, config), manager_(manager) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  TaskManagerNode * manager_;
};

class RunRailTransition : public BT::StatefulActionNode
{
public:
  RunRailTransition(const std::string & name, const BT::NodeConfiguration & config,
    TaskManagerNode * manager)
  : BT::StatefulActionNode(name, config), manager_(manager) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  TaskManagerNode * manager_;
};

class TaskManagerNode : public rclcpp::Node
{
public:
  using Follow = wr_interfaces::action::FollowPerson;
  using Transition = wr_interfaces::action::ExecuteRailTransition;
  using NavigateHome = nav2_msgs::action::NavigateToPose;
  using FollowGoalHandle = rclcpp_action::ClientGoalHandle<Follow>;
  using TransitionGoalHandle = rclcpp_action::ClientGoalHandle<Transition>;
  using NavigateGoalHandle = rclcpp_action::ClientGoalHandle<NavigateHome>;
  enum class AsyncState : std::uint8_t {IDLE, STARTING, RUNNING, SUCCESS, FAILURE};

  TaskManagerNode()
  : Node("wr_task_manager")
  {
    // 入口置信度偏高可减少误进轨，但会增加无法触发的概率；
    // 实车应用录制的 MID-360S 数据调整 entry_confidence。
    desired_gap_ = declare_parameter("desired_gap", 0.30);
    reverse_timeout_ = declare_parameter("reverse_exit_timeout", 180.0);
    if (!std::isfinite(reverse_timeout_) || reverse_timeout_ <= 0) {
      throw std::invalid_argument("invalid reverse_exit_timeout");
    }
    transition_timeout_ = declare_parameter("transition_timeout", 45.0);
    entry_confidence_ = declare_parameter("entry_confidence", 0.70);
    person_beyond_entry_ = declare_parameter("person_beyond_entry", 0.15);
    localization_timeout_ = declare_parameter("global_localization_timeout", 0.50);
    resume_sensor_timeout_ = declare_parameter("resume_sensor_timeout", 0.50);
    tick_rate_ = declare_parameter("tick_rate", 20.0);
    autonomy_armed_.store(declare_parameter("autonomy_enabled_at_startup", true));
    motion_client_ = create_client<wr_interfaces::srv::SetMotionSource>("set_motion_source");
    follow_client_ = rclcpp_action::create_client<Follow>(this, "follow_person");
    transition_client_ = rclcpp_action::create_client<Transition>(
      this, "execute_rail_transition");
    navigate_client_ = rclcpp_action::create_client<NavigateHome>(this, "navigate_to_pose");
    return_status_publisher_ = create_publisher<wr_interfaces::msg::ReturnHomeStatus>(
      "return_home_status", 10);
    control_publisher_ = create_publisher<wr_interfaces::msg::ChassisControlCommand>(
      "chassis_control_command", 10);
    request_subscription_ = create_subscription<std_msgs::msg::UInt8>(
      "rail_transition_request", 10,
      [this](std_msgs::msg::UInt8::SharedPtr message) {
        if (message->data == Transition::Goal::ENTER ||
          message->data == Transition::Goal::EXIT_FORWARD)
        {
          transition_request_.store(message->data);
        }
      });
    chassis_subscription_ = create_subscription<wr_interfaces::msg::ChassisState>(
      "chassis_state", 10,
      [this](wr_interfaces::msg::ChassisState::SharedPtr message) {
        chassis_received_ns_ = steady_now_ns();
        chassis_mode_.store(message->active_mode);
        chassis_control_source_.store(message->active_control_source);
        chassis_safe_.store(
          message->enabled && message->motor_power_ready && !message->physical_estop && !message->chassis_fault_bits);
        // STM32 遥控接管或撤销自动授权后，立即解除上位机自动锁定。
        // 遥控释放后不会自动恢复旧任务，必须重新收到 /autonomy_enable=true。
        if (message->active_control_source !=
          wr_interfaces::msg::ChassisState::SOURCE_AUTONOMOUS)
        {
          autonomy_armed_.store(false);
        } else if (resume_requested_.load() &&
          message->active_mode == resume_mode_.load())
        {
          resume_requested_.store(false);
          autonomy_armed_.store(true);
          if (message->active_mode == wr_interfaces::msg::ChassisState::MODE_RAIL_ENTRY) {
            automatic_entry_armed_.store(false);
            transition_request_.store(Transition::Goal::ENTER);
          }
        }
      });
    autonomy_subscription_ = create_subscription<std_msgs::msg::Bool>(
      "autonomy_enable", 10,
      [this](std_msgs::msg::Bool::SharedPtr message) {
        if (!message->data) {
          resume_requested_.store(false);
          autonomy_armed_.store(false);
          return;
        }
        request_autonomy_resume();
      });
    return_request_subscription_ = create_subscription<std_msgs::msg::Bool>(
      "return_home_request", 10,
      [this](std_msgs::msg::Bool::SharedPtr message) {
        if (message->data) {
          if (return_requested_.load() || !autonomy_enabled()) {return;}
          // Reject an uncalibrated target before leaving the rail or assigning motion.
          if (!home_fresh()) {
            tree_.haltTree();
            fail_return("no verified home pose; no exit or navigation started");
            return;
          }
          // Invalidate any queued follow callback before requesting a new owner.
          if (follow_state_.load() != AsyncState::IDLE) {stop_follow();}
          selected_home_ = home_pose_.pose;
          return_requested_.store(true);
          return_start_ns_ = steady_now_ns();
          return_state_.store(AsyncState::IDLE);
          publish_return_status(
            wr_interfaces::msg::ReturnHomeStatus::PREPARING,
            "return-to-fixed-home requested");
        } else {
          if (!return_requested_.exchange(false)) {return;}
          autonomy_armed_.store(false);
          tree_.haltTree();
          stop_return_home();
        }
      });
    home_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "home_pose", rclcpp::QoS(1).reliable().transient_local(),
      [this](geometry_msgs::msg::PoseStamped::SharedPtr message) {
        std::lock_guard<std::mutex> lock(home_mutex_);
        const auto & p = message->pose.position;
        const auto & q = message->pose.orientation;
        home_pose_received_ = message->header.frame_id == "map" &&
          std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
          std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 0.01;
        if (home_pose_received_) {
          home_pose_ = *message;
          home_received_ns_ = steady_now_ns();
        }
      });
    localization_subscription_ =
      create_subscription<wr_interfaces::msg::GlobalLocalizationStatus>(
      "global_localization_status", 10,
      [this](wr_interfaces::msg::GlobalLocalizationStatus::SharedPtr message) {
        const auto age = now().seconds() - (message->header.stamp.sec +
          1e-9 * message->header.stamp.nanosec);
        localization_ready_.store(message->map_loaded && message->localized &&
          message->header.frame_id == "map" && message->header.stamp.sec >= 0 &&
          message->header.stamp.nanosec < 1000000000 && age >= 0 && age <= localization_timeout_);
        localization_received_ns_.store(steady_now_ns());
      });
    estimate_subscription_ = create_subscription<wr_interfaces::msg::RailEntryEstimate>(
      "rail_entry_estimate", 10,
      [this](wr_interfaces::msg::RailEntryEstimate::SharedPtr message) {
        latest_estimate_ = *message;
        estimate_state_.store(message->traversability);
        estimate_confidence_.store(message->confidence);
        estimate_received_ns_.store(steady_now_ns());
        // 同一个轨道入口只允许自动触发一次。离轨后旧入口可能
        // 仍短时留在感知视野中，不能因为人仍在前方就立即重新进轨。
        // 感知经历一次非可通行/低置信区域后，才认为已离开旧入口并
        // 为下一条轨道重新开门。
        if (message->traversability == wr_interfaces::msg::RailEntryEstimate::NO_RAIL)
        {
          automatic_entry_armed_.store(true);
        }
        maybe_request_entry();
      });
    engagement_subscription_ =
      create_subscription<wr_interfaces::msg::RailEngagementState>(
      "rail_engagement_state", 10,
      [this](wr_interfaces::msg::RailEngagementState::SharedPtr message) {
        engagement_state_.store(message->state);
        engagement_received_ns_.store(steady_now_ns());
      });
    follow_status_subscription_ = create_subscription<wr_entry::Status>(
      "person_follow_status", 10, [this](wr_entry::Status::SharedPtr message) {
        latest_follow_ = *message;
        maybe_request_entry();
      });
    target_subscription_ = create_subscription<wr_interfaces::msg::TrackedPerson>(
      "tracked_person", 10,
      [this](wr_interfaces::msg::TrackedPerson::SharedPtr message) {
        latest_target_ = *message;
        maybe_request_entry();
      });
    factory_.registerBuilder<TransitionRequested>(
      "TransitionRequested",
      [this](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<TransitionRequested>(name, config, this);
      });
    factory_.registerBuilder<AutonomyEnabled>(
      "AutonomyEnabled",
      [this](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<AutonomyEnabled>(name, config, this);
      });
    factory_.registerBuilder<ReturnHomeRequested>(
      "ReturnHomeRequested",
      [this](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<ReturnHomeRequested>(name, config, this);
      });
    factory_.registerBuilder<PrepareReturnSurface>(
      "PrepareReturnSurface",
      [this](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<PrepareReturnSurface>(name, config, this);
      });
    factory_.registerBuilder<RunReturnHome>(
      "RunReturnHome",
      [this](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<RunReturnHome>(name, config, this);
      });
    factory_.registerBuilder<RunPersonFollow>(
      "RunPersonFollow",
      [this](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<RunPersonFollow>(name, config, this);
      });
    factory_.registerBuilder<RunRailTransition>(
      "RunRailTransition",
      [this](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<RunRailTransition>(name, config, this);
      });
    const auto xml = ament_index_cpp::get_package_share_directory("wr_task_manager") +
      "/behavior_trees/person_follow.xml";
    tree_ = factory_.createTreeFromFile(xml);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / tick_rate_)),
      [this]() {
        if (return_requested_.load()) {
          const auto state = return_state();
          const bool navigating = state == AsyncState::STARTING || state == AsyncState::RUNNING;
          if (!home_fresh() || selected_home_ != home_pose_.pose ||
            !autonomy_enabled() || !chassis_safe_.load() ||
            chassis_control_source_.load() != wr_interfaces::msg::ChassisState::SOURCE_AUTONOMOUS ||
            steady_now_ns() - chassis_received_ns_ > 250000000LL ||
            (navigating && (!global_localization_ready() ||
              chassis_mode_.load() != wr_interfaces::msg::ChassisState::MODE_FREE_SURFACE)) ||
            (state == AsyncState::STARTING && steady_now_ns() - nav_start_ns_ > 5000000000LL) ||
            (state == AsyncState::IDLE && (steady_now_ns() - return_start_ns_) * 1e-9 >
              reverse_timeout_ + 5.0))
          {
            tree_.haltTree();
            fail_return("return interrupted: check fixed home, authorization, chassis, localization or timeout");
            return;
          }
        }
        const auto status = tree_.tickRoot();
        if (status != BT::NodeStatus::RUNNING) {
          tree_.haltTree();
        }
      });
  }

  ~TaskManagerNode() override
  {
    // 在 Action 客户端等 ROS 成员销毁前先停止行为树。
    // BehaviorTree 的析构可能调用 onHalted()，若依赖的客户端已
    // 按成员逆序销毁，节点会在演示关闭时访问无效对象。
    if (timer_) {
      timer_->cancel();
    }
    tree_.haltTree();
  }

  bool transition_requested() const {return transition_request_.load() != 0;}
  bool return_home_requested() const {return return_requested_.load();}
  bool return_home_branch_ready() const
  {
    const auto mode = chassis_mode_.load();
    return return_home_requested() &&
      mode != wr_interfaces::msg::ChassisState::MODE_RAIL_ENTRY &&
      mode != wr_interfaces::msg::ChassisState::MODE_RAIL_EXIT;
  }
  bool autonomy_enabled() const {return autonomy_armed_.load();}
  AsyncState follow_state() const {return follow_state_.load();}
  AsyncState transition_state() const {return transition_state_.load();}
  AsyncState return_state() const {return return_state_.load();}

  bool global_localization_ready() const
  {
    const auto received = localization_received_ns_.load();
    if (!localization_ready_.load() || received == 0) {
      return false;
    }
    return static_cast<double>(steady_now_ns() - received) * 1.0e-9 <= localization_timeout_;
  }

  void fail_return(const std::string & reason)
  {
    return_requested_.store(false);
    autonomy_armed_.store(false);
    resume_requested_.store(false);
    ++return_generation_;
    return_state_.store(AsyncState::FAILURE);
    select_motion_source(wr_interfaces::srv::SetMotionSource::Request::NONE, nullptr);
    navigate_client_->async_cancel_all_goals();
    publish_return_status(wr_interfaces::msg::ReturnHomeStatus::FAILED, reason);
  }

  AsyncState begin_return_preparation()
  {
    const auto mode = chassis_mode_.load();
    if (mode == wr_interfaces::msg::ChassisState::MODE_FREE_SURFACE) {
      publish_return_status(
        wr_interfaces::msg::ReturnHomeStatus::PREPARING,
        "free-surface mode confirmed");
      return AsyncState::SUCCESS;
    }
    if (mode != wr_interfaces::msg::ChassisState::MODE_ON_RAIL) {
      publish_return_status(
        wr_interfaces::msg::ReturnHomeStatus::FAILED,
        "return request rejected during an unfinished rail transition");
      return AsyncState::FAILURE;
    }
    transition_state_.store(AsyncState::IDLE);
    transition_request_.store(Transition::Goal::EXIT_REVERSE);
    start_transition();
    publish_return_status(
      wr_interfaces::msg::ReturnHomeStatus::PREPARING,
      "leaving rail before global return");
    return AsyncState::RUNNING;
  }

  AsyncState return_preparation_state()
  {
    if (chassis_mode_.load() == wr_interfaces::msg::ChassisState::MODE_FREE_SURFACE &&
      transition_state_.load() == AsyncState::SUCCESS)
    {
      transition_request_.store(0);
      transition_state_.store(AsyncState::IDLE);
      return AsyncState::SUCCESS;
    }
    return transition_state_.load() == AsyncState::FAILURE ?
           AsyncState::FAILURE : AsyncState::RUNNING;
  }

  void cancel_return_preparation()
  {
    if (transition_state_.load() == AsyncState::STARTING ||
      transition_state_.load() == AsyncState::RUNNING)
    {
      stop_transition();
    }
  }

  void start_follow()
  {
    // generation 编号用于丢弃取消前已在途中的异步回调，
    // 防止旧 Action 回调抢回新任务的控制权。
    if (return_home_requested() ||
      follow_state_.exchange(AsyncState::STARTING) != AsyncState::IDLE) {return;}
    const auto generation = ++follow_generation_;
    select_motion_source(wr_interfaces::srv::SetMotionSource::Request::PERSON_FOLLOW,
      [this, generation](bool accepted) {
        if (follow_generation_.load() != generation) {return;}
        if (!accepted || !follow_client_->action_server_is_ready()) {
          follow_state_.store(AsyncState::FAILURE);
          return;
        }
        Follow::Goal goal;
        goal.session_id = 0;
        goal.desired_front_gap = static_cast<float>(desired_gap_);
        goal.lost_wait_timeout = 60.0F;
        goal.search_radius = 3.0F;
        goal.allow_target_rebind = false;
        auto options = rclcpp_action::Client<Follow>::SendGoalOptions();
        options.goal_response_callback = [this, generation](FollowGoalHandle::SharedPtr handle) {
          if (follow_generation_.load() != generation) {
            if (handle) {follow_client_->async_cancel_goal(handle);}
            return;
          }
          follow_state_.store(handle ? AsyncState::RUNNING : AsyncState::FAILURE);
        };
        options.result_callback = [this, generation](const FollowGoalHandle::WrappedResult & result) {
          if (follow_generation_.load() != generation) {return;}
          follow_state_.store(
            result.code == rclcpp_action::ResultCode::SUCCEEDED ?
            AsyncState::SUCCESS : AsyncState::FAILURE);
        };
        follow_client_->async_send_goal(goal, options);
      });
  }

  void stop_follow()
  {
    if (follow_state_.load() == AsyncState::IDLE) {return;}
    ++follow_generation_;
    follow_client_->async_cancel_all_goals();
    follow_state_.store(AsyncState::IDLE);
    if (!transition_requested() && !return_home_requested()) {
      select_motion_source(wr_interfaces::srv::SetMotionSource::Request::NONE, nullptr);
    }
  }

  void start_transition()
  {
    // 过渡状态机启动前先将速度源切换为 RAIL_TRANSITION，
    // Action 结束后先释放速度源，再对行为树报告终态。
    if (transition_state_.exchange(AsyncState::STARTING) != AsyncState::IDLE) {return;}
    const auto generation = ++transition_generation_;
    const auto operation = transition_request_.load();
    select_motion_source(wr_interfaces::srv::SetMotionSource::Request::RAIL_TRANSITION,
      [this, operation, generation](bool accepted) {
        if (transition_generation_.load() != generation) {return;}
        if (!accepted || !transition_client_->action_server_is_ready()) {
          transition_state_.store(AsyncState::FAILURE);
          return;
        }
        Transition::Goal goal;
        goal.operation = operation;
        goal.timeout = static_cast<float>(operation == Transition::Goal::EXIT_REVERSE ?
          reverse_timeout_ : transition_timeout_);
        auto options = rclcpp_action::Client<Transition>::SendGoalOptions();
        options.goal_response_callback =
          [this, generation](TransitionGoalHandle::SharedPtr handle) {
          if (transition_generation_.load() != generation) {
            if (handle) {transition_client_->async_cancel_goal(handle);}
            return;
          }
          transition_state_.store(handle ? AsyncState::RUNNING : AsyncState::FAILURE);
        };
        options.result_callback =
          [this, generation](const TransitionGoalHandle::WrappedResult & result) {
          if (transition_generation_.load() != generation) {return;}
          transition_request_.store(0);
          const auto terminal_state =
            result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
            result.result->success ?
            AsyncState::SUCCESS : AsyncState::FAILURE;
          select_motion_source(
            wr_interfaces::srv::SetMotionSource::Request::NONE,
            [this, terminal_state, generation](bool) {
              if (transition_generation_.load() == generation) {
                transition_state_.store(terminal_state);
              }
            });
        };
        transition_client_->async_send_goal(goal, options);
      });
  }

  void stop_transition()
  {
    ++transition_generation_;
    transition_client_->async_cancel_all_goals();
    transition_state_.store(AsyncState::IDLE);
    transition_request_.store(0);
    select_motion_source(wr_interfaces::srv::SetMotionSource::Request::NONE, nullptr);
  }

  void start_return_home()
  {
    AsyncState idle = AsyncState::IDLE;
    if (!return_state_.compare_exchange_strong(idle, AsyncState::STARTING)) {return;}
    nav_start_ns_ = steady_now_ns();
    geometry_msgs::msg::PoseStamped goal_pose;
    {
      std::lock_guard<std::mutex> lock(home_mutex_);
      if (!home_pose_received_ || home_pose_.header.frame_id != "map") {
        select_motion_source(wr_interfaces::srv::SetMotionSource::Request::NONE, nullptr);
        return_state_.store(AsyncState::FAILURE);
        return_requested_.store(false);
        autonomy_armed_.store(false);
        publish_return_status(
          wr_interfaces::msg::ReturnHomeStatus::FAILED,
          "fixed home pose is unavailable or not expressed in map frame");
        return;
      }
      goal_pose = home_pose_;
    }
    if (!global_localization_ready()) {
      select_motion_source(wr_interfaces::srv::SetMotionSource::Request::NONE, nullptr);
      return_state_.store(AsyncState::FAILURE);
      return_requested_.store(false);
      autonomy_armed_.store(false);
      publish_return_status(
        wr_interfaces::msg::ReturnHomeStatus::FAILED,
        "global localization is missing, stale, or not trusted");
      return;
    }
    const auto generation = ++return_generation_;
    select_motion_source(wr_interfaces::srv::SetMotionSource::Request::FREE_NAVIGATION,
      [this, generation, goal_pose](bool accepted) {
        if (return_generation_.load() != generation) {return;}
        if (!accepted || !global_localization_ready() || !navigate_client_->action_server_is_ready()) {
          return_state_.store(AsyncState::FAILURE);
          return_requested_.store(false);
          autonomy_armed_.store(false);
          publish_return_status(
            wr_interfaces::msg::ReturnHomeStatus::FAILED,
            accepted ? "Nav2 NavigateToPose server is unavailable" :
            "free-navigation motion source was not granted");
          select_motion_source(wr_interfaces::srv::SetMotionSource::Request::NONE, nullptr);
          return;
        }
        NavigateHome::Goal goal;
        goal.pose = goal_pose;
        goal.behavior_tree = ament_index_cpp::get_package_share_directory("wr_task_manager") +
          "/behavior_trees/return_navigation.xml";
        goal.pose.header.stamp = now();
        auto options = rclcpp_action::Client<NavigateHome>::SendGoalOptions();
        options.goal_response_callback =
          [this, generation](NavigateGoalHandle::SharedPtr handle) {
            if (return_generation_.load() != generation) {
              if (handle) {navigate_client_->async_cancel_goal(handle);}
              return;
            }
            return_state_.store(handle ? AsyncState::RUNNING : AsyncState::FAILURE);
            if (!handle) {
              return_requested_.store(false);
              autonomy_armed_.store(false);
              select_motion_source(wr_interfaces::srv::SetMotionSource::Request::NONE, nullptr);
            }
            publish_return_status(
              handle ? wr_interfaces::msg::ReturnHomeStatus::NAVIGATING :
              wr_interfaces::msg::ReturnHomeStatus::FAILED,
              handle ? "Nav2 is returning to the fixed home pose" :
              "Nav2 rejected the fixed home goal");
          };
        options.feedback_callback =
          [this, generation](NavigateGoalHandle::SharedPtr,
          const std::shared_ptr<const NavigateHome::Feedback> feedback) {
            if (return_generation_.load() != generation) {return;}
            return_distance_remaining_.store(static_cast<float>(feedback->distance_remaining));
          };
        options.result_callback =
          [this, generation](const NavigateGoalHandle::WrappedResult & result) {
            if (return_generation_.load() != generation) {return;}
            const bool arrived = result.code == rclcpp_action::ResultCode::SUCCEEDED &&
              global_localization_ready() && autonomy_enabled() && chassis_safe_.load() &&
              steady_now_ns() - chassis_received_ns_ <= 250000000LL &&
              chassis_mode_.load() == wr_interfaces::msg::ChassisState::MODE_FREE_SURFACE;
            return_state_.store(arrived ? AsyncState::SUCCESS : AsyncState::FAILURE);
            return_requested_.store(false);
            autonomy_armed_.store(false);
            select_motion_source(wr_interfaces::srv::SetMotionSource::Request::NONE, nullptr);
            publish_return_status(
              arrived ? wr_interfaces::msg::ReturnHomeStatus::ARRIVED :
              wr_interfaces::msg::ReturnHomeStatus::FAILED,
              arrived ? "fixed home pose reached; autonomous control disarmed" :
              "return navigation failed; chassis stopped and autonomy disarmed");
          };
        navigate_client_->async_send_goal(goal, options);
      });
  }

  void stop_return_home()
  {
    ++return_generation_;
    navigate_client_->async_cancel_all_goals();
    return_state_.store(AsyncState::IDLE);
    return_distance_remaining_.store(0.0F);
    select_motion_source(wr_interfaces::srv::SetMotionSource::Request::NONE, nullptr);
    publish_return_status(wr_interfaces::msg::ReturnHomeStatus::IDLE, "return task inactive");
  }

  void reset_follow() {follow_state_.store(AsyncState::IDLE);}
  void reset_transition() {transition_state_.store(AsyncState::IDLE);}

private:
  static std::int64_t steady_now_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void publish_return_status(std::uint8_t state, const std::string & reason)
  {
    wr_interfaces::msg::ReturnHomeStatus status;
    status.header.stamp = now();
    status.header.frame_id = "map";
    status.state = state;
    status.localization_ready = global_localization_ready();
    status.distance_remaining = return_distance_remaining_.load();
    status.reason = reason;
    return_status_publisher_->publish(status);
  }

  void select_motion_source(std::uint8_t source, std::function<void(bool)> callback)
  {
    if (!motion_client_->service_is_ready()) {
      if (callback) {callback(false);}
      return;
    }
    auto request = std::make_shared<wr_interfaces::srv::SetMotionSource::Request>();
    request->requested_source = source;
    motion_client_->async_send_request(
      request, [callback](rclcpp::Client<wr_interfaces::srv::SetMotionSource>::SharedFuture future) {
        if (callback) {callback(future.get()->accepted);}
      });
  }

  void request_autonomy_resume()
  {
    // 遥控仍在接管时，上位机不得抢占控制权。
    if (!chassis_safe_.load() ||
      chassis_control_source_.load() == wr_interfaces::msg::ChassisState::SOURCE_MANUAL)
    {
      autonomy_armed_.store(false);
      RCLCPP_WARN(get_logger(), "自主恢复被拒绝：底盘不安全或遥控仍在接管");
      return;
    }

    const auto now_ns = steady_now_ns();
    const auto estimate_ns = estimate_received_ns_.load();
    const auto engagement_ns = engagement_received_ns_.load();
    const bool estimate_fresh = estimate_ns > 0 &&
      static_cast<double>(now_ns - estimate_ns) * 1.0e-9 <= resume_sensor_timeout_;
    const bool engagement_fresh = engagement_ns > 0 &&
      static_cast<double>(now_ns - engagement_ns) * 1.0e-9 <= resume_sensor_timeout_;
    if (!estimate_fresh || !engagement_fresh) {
      autonomy_armed_.store(false);
      RCLCPP_WARN(get_logger(), "自主恢复保持停车：轨道感知或夹轨反馈超时");
      return;
    }

    const auto estimate = estimate_state_.load();
    const auto engagement = engagement_state_.load();
    std::uint8_t mode = wr_interfaces::msg::ChassisState::MODE_FREE_SURFACE;
    if (estimate == wr_interfaces::msg::RailEntryEstimate::NO_RAIL) {
      if (engagement != wr_interfaces::msg::RailEngagementState::DISENGAGED) {
        autonomy_armed_.store(false);
        RCLCPP_WARN(
          get_logger(), "自主恢复保持停车：雷达报告无轨道，但夹轨反馈未完全释放");
        return;
      }
      mode = wr_interfaces::msg::ChassisState::MODE_FREE_SURFACE;
    } else if (estimate == wr_interfaces::msg::RailEntryEstimate::PASSABLE) {
      if (engagement == wr_interfaces::msg::RailEngagementState::FULLY_ENGAGED) {
        mode = wr_interfaces::msg::ChassisState::MODE_ON_RAIL;
      } else if (engagement == wr_interfaces::msg::RailEngagementState::SENSOR_FAULT ||
        engagement == wr_interfaces::msg::RailEngagementState::UNKNOWN)
      {
        autonomy_armed_.store(false);
        RCLCPP_WARN(get_logger(), "自主恢复保持停车：夹轨反馈故障或未知");
        return;
      } else {
        mode = wr_interfaces::msg::ChassisState::MODE_RAIL_ENTRY;
      }
    } else {
      // BLOCKED、UNKNOWN 或 SENSOR_FAULT 都不能据此恢复运动。
      autonomy_armed_.store(false);
      RCLCPP_WARN(get_logger(), "自主恢复保持停车：轨道不可通行或感知状态未知");
      return;
    }

    transition_request_.store(0);
    resume_mode_.store(mode);
    resume_requested_.store(true);
    autonomy_armed_.store(false);
    wr_interfaces::msg::ChassisControlCommand command;
    command.header.stamp = now();
    command.sequence_id = ++control_sequence_;
    command.enable = true;
    command.requested_control_source =
      wr_interfaces::msg::ChassisControlCommand::SOURCE_AUTONOMOUS;
    command.requested_mode = mode;
    command.valid_for_ms = 500;
    control_publisher_->publish(command);
  }

  void maybe_request_entry()
  {
    // 只有轨道可通行、置信度达标且人已越过入口时才触发进轨。
    // entry_confidence 和 person_beyond_entry 是主要实车调参项。
    if (!autonomy_enabled() || !chassis_safe_.load() || !automatic_entry_armed_.load() ||
      steady_now_ns() - chassis_received_ns_ > 250000000LL ||
      follow_state_.load() != AsyncState::RUNNING ||
      !wr_entry::coherent(latest_follow_, latest_target_, latest_estimate_, now().nanoseconds()) ||
      transition_request_.load() != 0 ||
      return_home_requested() ||
      chassis_mode_.load() != wr_interfaces::msg::ChassisState::MODE_FREE_SURFACE ||
      latest_estimate_.traversability != wr_interfaces::msg::RailEntryEstimate::PASSABLE ||
      latest_estimate_.confidence < entry_confidence_ ||
      latest_target_.tracking_state != wr_interfaces::msg::TrackedPerson::TRACKED)
    {
      return;
    }
    const double dx = latest_target_.position.x - latest_estimate_.entry_pose.pose.position.x;
    const double dy = latest_target_.position.y - latest_estimate_.entry_pose.pose.position.y;
    const double along = dx * latest_estimate_.rail_direction.x +
      dy * latest_estimate_.rail_direction.y;
    const double across = std::abs(
      -dx * latest_estimate_.rail_direction.y + dy * latest_estimate_.rail_direction.x);
    if (along >= person_beyond_entry_ &&
      across <= 0.5 * latest_estimate_.rail_spacing + 0.15)
    {
      automatic_entry_armed_.store(false);
      transition_request_.store(Transition::Goal::ENTER);
    }
  }

  std::int64_t chassis_received_ns_{0}, return_start_ns_{0}, nav_start_ns_{0};
  double reverse_timeout_{180.0};
  double desired_gap_{0.30};
  double transition_timeout_{45.0};
  double entry_confidence_{0.70};
  double person_beyond_entry_{0.15};
  double localization_timeout_{0.50};
  double resume_sensor_timeout_{0.50};
  double tick_rate_{20.0};
  std::atomic<std::uint8_t> transition_request_{0};
  std::atomic<std::uint8_t> chassis_mode_{0};
  std::atomic<std::uint8_t> chassis_control_source_{0};
  std::atomic<bool> chassis_safe_{false};
  std::atomic<bool> autonomy_armed_{false};
  std::atomic<bool> resume_requested_{false};
  std::atomic<std::uint8_t> resume_mode_{wr_interfaces::msg::ChassisState::MODE_FREE_SURFACE};
  // 防止离轨后被同一个持续发布的入口估计立即再次触发进轨。
  std::atomic<bool> automatic_entry_armed_{true};
  std::atomic<bool> return_requested_{false};
  std::atomic<bool> localization_ready_{false};
  std::atomic<std::int64_t> localization_received_ns_{0};
  std::atomic<std::int64_t> estimate_received_ns_{0};
  std::atomic<std::int64_t> engagement_received_ns_{0};
  std::atomic<std::uint8_t> estimate_state_{wr_interfaces::msg::RailEntryEstimate::UNKNOWN};
  std::atomic<float> estimate_confidence_{0.0F};
  std::atomic<std::uint8_t> engagement_state_{
    wr_interfaces::msg::RailEngagementState::UNKNOWN};
  std::atomic<std::uint32_t> control_sequence_{0};
  std::atomic<AsyncState> follow_state_{AsyncState::IDLE};
  std::atomic<AsyncState> transition_state_{AsyncState::IDLE};
  std::atomic<AsyncState> return_state_{AsyncState::IDLE};
  std::atomic<std::uint64_t> follow_generation_{0};
  std::atomic<std::uint64_t> transition_generation_{0};
  std::atomic<std::uint64_t> return_generation_{0};
  std::atomic<float> return_distance_remaining_{0.0F};
  wr_interfaces::msg::RailEntryEstimate latest_estimate_;
  wr_entry::Status latest_follow_;
  rclcpp::Subscription<wr_entry::Status>::SharedPtr follow_status_subscription_;
  wr_interfaces::msg::TrackedPerson latest_target_;
  geometry_msgs::msg::PoseStamped home_pose_;
  // Fixed home is published at 1 Hz. Check both source time and receipt time.
  bool home_fresh()
  {
    const auto & stamp = home_pose_.header.stamp;
    const auto ns = static_cast<int64_t>(stamp.sec)*1000000000LL + stamp.nanosec;
    const auto age = now().nanoseconds() - ns;
    return home_pose_received_ && ns > 0 && stamp.nanosec < 1000000000 &&
      age >= 0 && age <= 2500000000LL && steady_now_ns() - home_received_ns_ <= 2500000000LL;
  }
  int64_t home_received_ns_{0};
  geometry_msgs::msg::Pose selected_home_;
  bool home_pose_received_{false};
  std::mutex home_mutex_;
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  rclcpp::Client<wr_interfaces::srv::SetMotionSource>::SharedPtr motion_client_;
  rclcpp_action::Client<Follow>::SharedPtr follow_client_;
  rclcpp_action::Client<Transition>::SharedPtr transition_client_;
  rclcpp_action::Client<NavigateHome>::SharedPtr navigate_client_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr request_subscription_;
  rclcpp::Subscription<wr_interfaces::msg::ChassisState>::SharedPtr chassis_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr autonomy_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr return_request_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr home_pose_subscription_;
  rclcpp::Subscription<wr_interfaces::msg::GlobalLocalizationStatus>::SharedPtr
    localization_subscription_;
  rclcpp::Subscription<wr_interfaces::msg::RailEntryEstimate>::SharedPtr estimate_subscription_;
  rclcpp::Subscription<wr_interfaces::msg::RailEngagementState>::SharedPtr
    engagement_subscription_;
  rclcpp::Subscription<wr_interfaces::msg::TrackedPerson>::SharedPtr target_subscription_;
  rclcpp::Publisher<wr_interfaces::msg::ReturnHomeStatus>::SharedPtr return_status_publisher_;
  rclcpp::Publisher<wr_interfaces::msg::ChassisControlCommand>::SharedPtr control_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

BT::NodeStatus AutonomyEnabled::tick()
{
  return manager_->autonomy_enabled() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::NodeStatus ReturnHomeRequested::tick()
{
  return manager_->return_home_branch_ready() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::NodeStatus PrepareReturnSurface::onStart()
{
  const auto state = manager_->begin_return_preparation();
  owns_transition_ = state == TaskManagerNode::AsyncState::RUNNING;
  if (state == TaskManagerNode::AsyncState::SUCCESS) {return BT::NodeStatus::SUCCESS;}
  if (state == TaskManagerNode::AsyncState::FAILURE) {
    manager_->fail_return("return preparation unavailable");
    return BT::NodeStatus::RUNNING;
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus PrepareReturnSurface::onRunning()
{
  const auto state = manager_->return_preparation_state();
  if (state == TaskManagerNode::AsyncState::SUCCESS) {
    owns_transition_ = false;
    return BT::NodeStatus::SUCCESS;
  }
  if (state == TaskManagerNode::AsyncState::FAILURE) {
    owns_transition_ = false;
    manager_->stop_transition();
    manager_->fail_return("reverse exit failed; manual recovery required");
    return BT::NodeStatus::RUNNING;
  }
  return BT::NodeStatus::RUNNING;
}

void PrepareReturnSurface::onHalted()
{
  if (owns_transition_) {manager_->cancel_return_preparation();}
  owns_transition_ = false;
}

BT::NodeStatus RunReturnHome::onStart()
{
  manager_->start_return_home();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus RunReturnHome::onRunning()
{
  // 到达或失败后，管理器会撤销自动授权并保持底盘停止；
  // 本节点维持 RUNNING，下一次 tick 由 AutonomyEnabled 终止整棵树。
  return BT::NodeStatus::RUNNING;
}

void RunReturnHome::onHalted()
{
  const auto state = manager_->return_state();
  if (state == TaskManagerNode::AsyncState::STARTING ||
    state == TaskManagerNode::AsyncState::RUNNING)
  {
    manager_->stop_return_home();
  }
}

BT::NodeStatus TransitionRequested::tick()
{
  return manager_->transition_requested() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::NodeStatus RunPersonFollow::onStart()
{
  manager_->start_follow();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus RunPersonFollow::onRunning()
{
  const auto state = manager_->follow_state();
  if (state == TaskManagerNode::AsyncState::FAILURE) {
    manager_->reset_follow();
    return BT::NodeStatus::FAILURE;
  }
  if (state == TaskManagerNode::AsyncState::SUCCESS) {
    manager_->reset_follow();
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void RunPersonFollow::onHalted() {manager_->stop_follow();}

BT::NodeStatus RunRailTransition::onStart()
{
  manager_->start_transition();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus RunRailTransition::onRunning()
{
  const auto state = manager_->transition_state();
  if (state == TaskManagerNode::AsyncState::FAILURE) {
    manager_->reset_transition();
    return BT::NodeStatus::FAILURE;
  }
  if (state == TaskManagerNode::AsyncState::SUCCESS) {
    manager_->reset_transition();
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

void RunRailTransition::onHalted() {manager_->stop_transition();}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TaskManagerNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
