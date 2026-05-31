cmake_minimum_required(VERSION 3.27)
project(STL_BOW_Lite)

set(CMAKE_CXX_STANDARD 17)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(YAML-CPP REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem program_options serialization)
include_directories(
        ${CMAKE_CURRENT_BINARY_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${PROJECT_SOURCE_DIR}/ompl
        ${EIGEN3_INCLUDE_DIR}
        include
        include/limbo
)

add_executable(STL_BOW_Lite
        main.cpp src/MultiRobotPlanner.cpp
        )
add_subdirectory(ompl)
target_link_libraries(${PROJECT_NAME}
        ompl
        -lnlopt_cxx
        -lfcl
        -lccd
        yaml-cpp::yaml-cpp
        ${Boost_PROGRAM_OPTIONS_LIBRARY}
)

add_subdirectory(single_robot)