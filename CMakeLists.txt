cmake_minimum_required(VERSION 3.28)
project(behavior_planner VERSION 0.1.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---- ROS 2 ----

find_package(ament_cmake QUIET)
if(NOT ament_cmake_FOUND)
    message(FATAL_ERROR "ROS 2 is not active here. Run its setup script in a terminal and start the build or Visual Studio from that terminal.")
endif()
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

# ---- BehaviorTree.CPP: a ROS 2 package on Ubuntu, a download on Windows ----

find_package(behaviortree_cpp CONFIG QUIET)
if(TARGET behaviortree_cpp::behaviortree_cpp)
    set(BEHAVIOR_TREE behaviortree_cpp::behaviortree_cpp)
else()
    include(FetchContent)
    FetchContent_Declare(behaviortree_cpp
        URL https://codeload.github.com/BehaviorTree/BehaviorTree.CPP/tar.gz/refs/tags/4.11.0
        URL_HASH SHA256=90a57a10c31beb95e8c5acc34521fc6bc55ce2c662ddba8cd2d53358b37586e7
        DOWNLOAD_EXTRACT_TIMESTAMP OFF
        EXCLUDE_FROM_ALL    # build only what the planner uses
        SYSTEM              # no compiler warnings from its headers
    )
    block()
        set(BTCPP_SHARED_LIBS OFF)
        set(BTCPP_BUILD_TOOLS OFF)
        set(BTCPP_EXAMPLES OFF)
        set(BTCPP_GROOT_INTERFACE OFF)
        set(BTCPP_SQLITE_LOGGING OFF)
        set(BUILD_TESTING OFF)
        set(CMAKE_DISABLE_FIND_PACKAGE_ament_cmake ON)    # build it as a normal library, not as a ROS 2 package
        set(ament_cmake_FOUND OFF)
        if(TARGET tinyxml2::tinyxml2)
            set(USE_VENDORED_TINYXML2 OFF)    # ROS 2 has already loaded this library
        endif()
        FetchContent_MakeAvailable(behaviortree_cpp)
    endblock()
    set(BEHAVIOR_TREE BT::behaviortree_cpp)
endif()

# ---- Messages: ROS 2 generates C++ classes from the files in msg ----

rosidl_generate_interfaces(${PROJECT_NAME}
    msg/Agent.msg
    msg/AgentArray.msg
    msg/SpeedCommand.msg
    DEPENDENCIES geometry_msgs std_msgs
)
rosidl_get_typesupport_target(MESSAGES ${PROJECT_NAME} rosidl_typesupport_cpp)

# Settings for the targets below
if(MSVC)
    add_compile_options(/W4)
    add_compile_definitions(NOMINMAX)    # the Windows headers must not define min and max
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---- planner_core: planner and simulation, without ROS 2 code ----

add_library(planner_core STATIC
    include/planner/behavior/Actions.h
    include/planner/behavior/BehaviorPlanner.h
    include/planner/behavior/Decision.h
    include/planner/behavior/PlannerConfig.h
    include/planner/behavior/Situation.h
    include/planner/behavior/World.h
    include/planner/routing/Path.h
    include/planner/routing/RoadGraph.h
    include/planner/routing/RoutePlanner.h
    include/planner/simulation/Scenario.h
    include/planner/simulation/Simulator.h
    src/behavior/Actions.cpp
    src/behavior/BehaviorPlanner.cpp
    src/behavior/Situation.cpp
    src/routing/Path.cpp
    src/routing/RoadGraph.cpp
    src/routing/RoutePlanner.cpp
    src/simulation/Scenario.cpp
    src/simulation/Simulator.cpp
)
target_include_directories(planner_core PUBLIC include)
target_link_libraries(planner_core PUBLIC ${BEHAVIOR_TREE})

# ---- ROS 2 nodes ----

add_executable(planner_node ros/PlannerNode.cpp ros/Conversions.h ros/NodeHelpers.h)
add_executable(simulator_node ros/SimulatorNode.cpp ros/Conversions.h ros/NodeHelpers.h)
add_executable(visualizer_node ros/VisualizerNode.cpp ros/Conversions.h ros/NodeHelpers.h)

foreach(node planner_node simulator_node visualizer_node)
    target_link_libraries(${node} PRIVATE
        planner_core
        ${MESSAGES}
        ${geometry_msgs_TARGETS}
        ${nav_msgs_TARGETS}
        ${std_msgs_TARGETS}
        ${visualization_msgs_TARGETS}
        rclcpp::rclcpp
        tf2_ros::tf2_ros
    )
endforeach()

install(TARGETS planner_node simulator_node visualizer_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

# ---- Tests: GoogleTest comes with ROS 2 ----

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest_executable(planner_tests
        tests/BehaviorPlannerTest.cpp
        tests/RoutingTest.cpp
        tests/ScenarioTest.cpp
    )
    target_link_libraries(planner_tests planner_core)

    include(GoogleTest)
    gtest_discover_tests(planner_tests DISCOVERY_MODE PRE_TEST)
endif()

ament_package()
