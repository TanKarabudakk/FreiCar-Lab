cmake_minimum_required(VERSION 3.0.2)
project(freicar_rc_agent)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
    roscpp
    tf2_ros
    tf2
    std_msgs
    freicar_rc_agent_msgs
    raiscar_msgs
        rospy
        std_msgs
        dynamic_reconfigure
        geometry_msgs
        nav_msgs
        message_generation
        roscpp
        rospy
        tf
        visualization_msgs
        tf2_eigen
        tf2_geometry_msgs
        cv_bridge

)

###################################
## catkin specific configuration ##
###################################

catkin_package(
    CATKIN_DEPENDS
    roscpp
    tf2
    tf2_ros
         std_msgs
        geometry_msgs
        nav_msgs
        rospy
)

###########
## Build ##
###########

include_directories(
    include
    ${catkin_INCLUDE_DIRS}
)

add_executable(
    ${PROJECT_NAME}_node
    src/agent.cpp
    src/agent_node.cpp
        src/pid.cpp
        src/controller.cpp
        src/pure_pursuit.cpp
        src/controller.cpp
        src/Map.cpp
        src/map_converter.cpp

)

target_link_libraries(
    ${PROJECT_NAME}_node
    ${catkin_LIBRARIES}
)
