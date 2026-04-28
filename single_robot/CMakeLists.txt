include_directories(../include)
add_executable(${PROJECT_NAME}_single_robot main.cpp)
target_link_libraries(${PROJECT_NAME}_single_robot
        ompl
        -lnlopt_cxx
        -lfcl
        -lccd
        yaml-cpp::yaml-cpp
        ${Boost_PROGRAM_OPTIONS_LIBRARY}
)
