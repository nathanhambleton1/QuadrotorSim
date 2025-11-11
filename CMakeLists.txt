cmake_minimum_required(VERSION 3.10)

project(quadrotor_project)

set(CMAKE_CXX_STANDARD 17)

include_directories(include)
include_directories(external/eigen/eigen-3.4.0)

add_executable(quadrotor
    src/main.cpp
    src/quad_dynamics.cpp
    src/controller_lqr.cpp
    src/planner_rrt.cpp
    src/environment.cpp
    src/utils.cpp
)

# If you later add Eigen, uncomment the following lines:
# find_package(Eigen3 REQUIRED)
# target_link_libraries(quadrotor Eigen3::Eigen)
