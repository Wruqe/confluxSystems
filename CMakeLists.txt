cmake_minimum_required(VERSION 3.8)
project(conflux_swarm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_library(swarm_core STATIC src/warehouse.cpp src/scheduler.cpp)
target_include_directories(swarm_core PUBLIC include)
target_compile_features(swarm_core PUBLIC cxx_std_17)
target_link_libraries(swarm_core PRIVATE nlohmann_json::nlohmann_json)

set(CONFLUX_LAYOUT "${CMAKE_CURRENT_SOURCE_DIR}/../../config/warehouse_layout.json"
    CACHE FILEPATH "Default layout to install with conflux_swarm")
install(FILES "${CONFLUX_LAYOUT}" DESTINATION share/${PROJECT_NAME}/config
        RENAME warehouse_layout.json)

find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(conflux_interfaces REQUIRED)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

add_executable(swarm_oop src/swarm_oop.cpp)
target_link_libraries(swarm_oop swarm_core)
set(node_dependencies
    ament_index_cpp
    rclcpp
    rclcpp_action
    nav_msgs
    nav2_msgs
    geometry_msgs
    conflux_interfaces
)
ament_target_dependencies(swarm_oop ${node_dependencies})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core swarm_core)
  target_compile_definitions(test_core PRIVATE TEST_LAYOUT="${CMAKE_CURRENT_SOURCE_DIR}/test/layout.json")

  ament_add_gtest(test_charging test/test_charging.cpp)
  target_link_libraries(test_charging swarm_core)
  ament_target_dependencies(test_charging ${node_dependencies})
endif()

install(TARGETS swarm_oop DESTINATION lib/${PROJECT_NAME})

include(FetchContent)

fetchcontent_declare(
    ftxui
    GIT_REPOSITORY https://github.com/ArthurSonzogni/FTXUI
    GIT_TAG v5.0.0
)

fetchcontent_makeavailable(ftxui)

add_executable(fleet_monitor src/fleet_monitor.cpp)
target_include_directories(fleet_monitor PRIVATE include)
target_compile_features(fleet_monitor PRIVATE cxx_std_17)

ament_target_dependencies(fleet_monitor
    rclcpp
    conflux_interfaces
)

target_link_libraries(fleet_monitor
    ftxui::screen
    ftxui::dom
    ftxui::component
)

install(
    TARGETS fleet_monitor
    DESTINATION lib/${PROJECT_NAME}
)
ament_package()
