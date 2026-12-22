cmake_minimum_required(VERSION 3.8)
project(wr_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(rclcpp REQUIRED)
add_library(wr_solver_contacts SHARED src/solver_contacts.cpp)
target_compile_features(wr_solver_contacts PRIVATE cxx_std_17)
ament_target_dependencies(wr_solver_contacts gazebo_dev gazebo_ros gazebo_msgs rclcpp)
install(TARGETS wr_solver_contacts LIBRARY DESTINATION lib)

install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})
install(
  PROGRAMS
    scripts/gazebo_command_adapter.py
    scripts/simulated_rail_constraint.py
    scripts/simulated_rail_contact.py
    scripts/simulated_rail_perception.py
    scripts/sim_chassis_backend.py
    scripts/greenhouse_mission.py
    scripts/greenhouse_bench.py
    scripts/demo_dashboard.py
    scripts/demo_follow_target.py
    scripts/verify_flat_ground.py
    scripts/verify_person_follow_workflow.py
    scripts/verify_static_rail.py
    scripts/verify_rail_motion.py
    scripts/verify_rail_clamp.py
    scripts/verify_staged_clamp_visibility.py
    scripts/verify_rail_entry.py
    scripts/verify_rail_entry_closed_loop.py
    scripts/verify_rail_entry_state_machine.py
    scripts/verify_staged_rail_entry.py
    scripts/verify_rail_entry_phased.py
    scripts/verify_rail_exit.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
