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
    src/simulation.cpp
)

# If you later add Eigen, uncomment the following lines:
# find_package(Eigen3 REQUIRED)
# target_link_libraries(quadrotor Eigen3::Eigen)

# Viewer executable (optional)
add_executable(viewer
    src/viewer.cpp
    src/simulation.cpp
    src/environment.cpp
    src/planner_rrt.cpp
    src/controller_lqr.cpp
    src/quad_dynamics.cpp
    src/utils.cpp
)

target_include_directories(viewer PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/imgui
    ${CMAKE_CURRENT_SOURCE_DIR}/external/glfw/include
)

# On Windows link against glfw and the system OpenGL library. If you install
# GLFW via vcpkg/choco or provide a system GLFW, make sure the GLFW library
# is discoverable by the linker. You can also vendor the glfw sources into
# external/glfw and add them to the build instead of linking a prebuilt lib.
# Link only system OpenGL by default; linking GLFW is optional and depends on your setup.
# If you have GLFW installed and want the full viewer, add the glfw library to this target.
target_link_libraries(viewer PRIVATE opengl32)
