cmake_minimum_required(VERSION 3.5)
project(tiago_the_explorer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(btcpp_ros2_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robot_swiss_knife_msgs REQUIRED)

set(THIS_PACKAGE_DEPS
    behaviortree_ros2::behaviortree_ros2
    ${btcpp_ros2_interfaces_TARGETS}
    ${std_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${vision_msgs_TARGETS}
    ${gazebo_msgs_TARGETS}
    ${robot_swiss_knife_msgs_TARGETS}
    ${tf2_TARGETS}
    ${tf2_ros_TARGETS}
)

include_directories(include)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Object.msg"
  DEPENDENCIES
    geometry_msgs
    vision_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

#############################################
# Gazebo model states subscription behaviour
#############################################
add_library(model_states_sub_plugin SHARED src/behaviours/model_states_sub_behaviour.cpp)
target_compile_definitions(model_states_sub_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(model_states_sub_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################
# Gazebo bounding box subscription behaviour
#############################################
add_library(bbox_sub_plugin SHARED src/behaviours/bbox_sub_behaviour.cpp)
target_compile_definitions(bbox_sub_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(bbox_sub_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for checking whether an object is near the robot
#############################################################
add_library(check_object_nearby_plugin SHARED src/behaviours/check_object_nearby_behaviour.cpp)
target_compile_definitions(check_object_nearby_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(check_object_nearby_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

##################################################
# Behaviour for calculating the values of symbols
##################################################
add_library(calculate_symbol_values_plugin SHARED
    src/behaviours/calculate_symbol_values_behaviour.cpp
    src/symbol_library.cpp)
target_compile_definitions(calculate_symbol_values_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(calculate_symbol_values_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

##################################################
# Behaviour for updating a robot's knowledge base
##################################################
add_library(update_kb_plugin SHARED src/behaviours/update_kb_behaviour.cpp)
target_compile_definitions(update_kb_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(update_kb_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################
# Behaviour for publishing object transforms
#############################################
add_library(store_object_poses_plugin SHARED src/behaviours/store_object_poses_behaviour.cpp)
target_compile_definitions(store_object_poses_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(store_object_poses_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for checking whether all objects have been found
#############################################################
add_library(check_exploration_done_plugin SHARED src/behaviours/check_exploration_done_behaviour.cpp)
target_compile_definitions(check_exploration_done_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(check_exploration_done_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")


#############################################################
# TODO: Include your newly added behaviours
#############################################################
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

#############################################################
# Behaviour for subscribing to the robot's camera images
#############################################################
add_library(camera_sub_plugin SHARED src/behaviours/camera_sub_behaviour.cpp)
target_compile_definitions(camera_sub_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(camera_sub_plugin ${THIS_PACKAGE_DEPS} ${sensor_msgs_TARGETS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for saving a camera image to disk as a PNG
#############################################################
add_library(save_image_plugin SHARED src/behaviours/save_image_behaviour.cpp)
target_compile_definitions(save_image_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(save_image_plugin ${THIS_PACKAGE_DEPS} ${sensor_msgs_TARGETS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for rotating towards and driving to a colour
#############################################################
add_library(approach_color_plugin SHARED src/behaviours/approach_color_behaviour.cpp)
target_compile_definitions(approach_color_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(approach_color_plugin ${THIS_PACKAGE_DEPS} ${sensor_msgs_TARGETS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for driving to the middle of a table edge
#############################################################
add_library(align_to_table_plugin SHARED src/behaviours/align_to_table_behaviour.cpp)
target_compile_definitions(align_to_table_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(align_to_table_plugin ${THIS_PACKAGE_DEPS} rclcpp_action::rclcpp_action
    ${control_msgs_TARGETS} ${trajectory_msgs_TARGETS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for picking up an object with MoveIt
#############################################################
add_library(pick_bowl_plugin SHARED src/behaviours/pick_bowl_behaviour.cpp)
target_compile_definitions(pick_bowl_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(pick_bowl_plugin ${THIS_PACKAGE_DEPS} rclcpp_action::rclcpp_action
    ${moveit_msgs_TARGETS} ${control_msgs_TARGETS} ${shape_msgs_TARGETS} ${trajectory_msgs_TARGETS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for selecting the next object to patrol to
#############################################################
add_library(select_next_object_plugin SHARED src/behaviours/select_next_object_behaviour.cpp)
target_compile_definitions(select_next_object_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(select_next_object_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for retrieving a stored object pose from TF
#############################################################
add_library(get_object_pose_plugin SHARED src/behaviours/get_object_pose_behaviour.cpp)
target_compile_definitions(get_object_pose_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(get_object_pose_plugin ${THIS_PACKAGE_DEPS} ${nav_msgs_TARGETS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for publishing a navigation goal on /goal_pose
#############################################################
add_library(send_navigation_goal_plugin SHARED src/behaviours/send_navigation_goal_behaviour.cpp)
target_compile_definitions(send_navigation_goal_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(send_navigation_goal_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for monitoring whether a goal has been reached
#############################################################
add_library(check_goal_reached_plugin SHARED src/behaviours/check_goal_reached_behaviour.cpp)
target_compile_definitions(check_goal_reached_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(check_goal_reached_plugin ${THIS_PACKAGE_DEPS} rclcpp_action::rclcpp_action ${nav2_msgs_TARGETS} "${cpp_typesupport_target}")

#############################################################
# 3D stationary obstacle footprint projector for SLAM & Nav2
#############################################################
add_executable(scan_3d_projector src/scan_3d_projector.cpp)
target_link_libraries(scan_3d_projector
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${vision_msgs_TARGETS}
  ${gazebo_msgs_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
)


##################
# Behaviour trees
##################
add_executable(tree_executor src/tree_executor.cpp)
target_link_libraries(tree_executor ${THIS_PACKAGE_DEPS})

install(TARGETS
  model_states_sub_plugin
  bbox_sub_plugin
  check_object_nearby_plugin
  calculate_symbol_values_plugin
  update_kb_plugin
  store_object_poses_plugin
  check_exploration_done_plugin
  select_next_object_plugin
  get_object_pose_plugin
  send_navigation_goal_plugin
  check_goal_reached_plugin
  camera_sub_plugin
  save_image_plugin
  approach_color_plugin
  pick_bowl_plugin
  align_to_table_plugin
  scan_3d_projector
  tree_executor
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  model_states_sub_plugin
  bbox_sub_plugin
  check_object_nearby_plugin
  calculate_symbol_values_plugin
  update_kb_plugin
  store_object_poses_plugin
  check_exploration_done_plugin
  select_next_object_plugin
  get_object_pose_plugin
  send_navigation_goal_plugin
  check_goal_reached_plugin
  camera_sub_plugin
  save_image_plugin
  approach_color_plugin
  pick_bowl_plugin
  align_to_table_plugin
  LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
  ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
  RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
)

install(DIRECTORY
  launch
  config
  worlds
  behaviour_trees
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
