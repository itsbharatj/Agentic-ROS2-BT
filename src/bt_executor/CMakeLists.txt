cmake_minimum_required(VERSION 3.16)
project(bt_executor)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(agentic_bt_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tinyxml2 REQUIRED)

add_executable(bt_executor src/main.cpp src/runtime.cpp src/nodes.cpp src/validator.cpp)
ament_target_dependencies(bt_executor agentic_bt_interfaces ament_index_cpp behaviortree_cpp
  geometry_msgs rclcpp rclcpp_action std_msgs)
target_link_libraries(bt_executor tinyxml2::tinyxml2)

install(TARGETS bt_executor DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/mock_skills.py scripts/run_tree.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY trees launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bt_executor test/test_bt_executor.py TIMEOUT 180
    ENV BT_EXECUTOR_BIN=$<TARGET_FILE:bt_executor>)
  ament_add_pytest_test(test_extended test/test_extended.py TIMEOUT 180
    ENV BT_EXECUTOR_BIN=$<TARGET_FILE:bt_executor>)
endif()
ament_package()
