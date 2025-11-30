cmake_minimum_required(VERSION 3.10)

project(quadrotor_project)

set(CMAKE_CXX_STANDARD 17)

include_directories(include)
include_directories(external/eigen/eigen-3.4.0)
include_directories(external/matplotplusplus/include)
option(BUILD_MATPLOT "Build Matplot++ as part of the project (may require dependencies)" OFF)

# Matplot++ header locations: prefer building the vendored Matplot++ (if
# enabled via BUILD_MATPLOT). Otherwise, enable USE_MATPLOT only if a
# fully-installed header set (including generated exports.h) is present.
if(BUILD_MATPLOT AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/matplotplusplus/source/CMakeLists.txt")
    message(STATUS "Matplot++ build enabled; will add_subdirectory(external/matplotplusplus/source)")
    # When build is enabled, the add_subdirectory step below will create the
    # library and the generated headers (exports.h). We don't set USE_MATPLOT
    # here because the add_subdirectory block will link the target.
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/matplotplusplus/source/matplot/matplot.h" AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/matplotplusplus/source/matplot/detail/exports.h")
    message(STATUS "Matplot++ headers found (installed-like layout). Enabling USE_MATPLOT")
    include_directories(${CMAKE_CURRENT_SOURCE_DIR}/external/matplotplusplus/source)
    add_compile_definitions(USE_MATPLOT=1)
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/matplotplusplus/include/matplot/matplot.h")
    message(STATUS "Matplot++ headers found under external/matplotplusplus/include (legacy stub). Enabling USE_MATPLOT")
    include_directories(${CMAKE_CURRENT_SOURCE_DIR}/external/matplotplusplus/include)
    add_compile_definitions(USE_MATPLOT=1)
else()
    message(STATUS "Matplot++ not enabled: using gnuplot fallback for plots. To build Matplot++, set -DBUILD_MATPLOT=ON and ensure dependencies are installed.")
endif()

add_executable(quadrotor
    src/main.cpp
    src/quad_dynamics.cpp
    src/controller_lqr.cpp
    src/planner_rrt.cpp
    src/environment.cpp
    src/utils.cpp
    src/plotting.cpp
    src/simulation.cpp
)

# If the Matplot++ source is vendored under external/matplotplusplus/source and
# the user explicitly requests building Matplot++, add it as a subdirectory so
# CMake generates exported headers (e.g. matplot/detail/exports.h) and creates
# the Matplot++ target. Building Matplot++ may require external dependencies
# (BLAS, LAPACK, etc.).
if(BUILD_MATPLOT)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/matplotplusplus/source/CMakeLists.txt")
        message(STATUS "Adding Matplot++ subdirectory to build (BUILD_MATPLOT=ON)")
        add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/external/matplotplusplus/source external/matplotplusplus_build)
        # Link the quadrotor target to the Matplot++ target
        if(TARGET Matplot++::matplot)
            target_link_libraries(quadrotor PRIVATE Matplot++::matplot)
        elseif(TARGET matplot)
            target_link_libraries(quadrotor PRIVATE matplot)
        endif()
    else()
        message(WARNING "BUILD_MATPLOT=ON but Matplot++ source not found under external/matplotplusplus/source")
    endif()
endif()

# If you later add Eigen, uncomment the following lines:
# find_package(Eigen3 REQUIRED)
# target_link_libraries(quadrotor Eigen3::Eigen)

################################################################################
# Viewer (optional) - build only when ImGui + GLFW (or user opt-in) are present
################################################################################

# Sources used by the viewer (always include the viewer glue code)
set(VIEWER_SOURCES
    src/viewer.cpp
    src/simulation.cpp
    src/environment.cpp
    src/planner_rrt.cpp
    src/controller_lqr.cpp
    src/quad_dynamics.cpp
    src/utils.cpp
)

# Detect a vendored ImGui in external/imgui
set(IMGUI_FOUND OFF)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/imgui/imgui.h")
    set(IMGUI_SOURCES
        ${CMAKE_CURRENT_SOURCE_DIR}/external/imgui/imgui.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/external/imgui/imgui_draw.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/external/imgui/imgui_widgets.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/external/imgui/imgui_tables.cpp
    )

    # ImGui backend sources may be placed in external/imgui/backends/ or directly in external/imgui/
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/imgui/backends")
        set(IMGUI_BACKENDS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/imgui/backends")
    else()
        set(IMGUI_BACKENDS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/imgui")
    endif()

    list(APPEND IMGUI_SOURCES
        ${IMGUI_BACKENDS_DIR}/imgui_impl_glfw.cpp
        ${IMGUI_BACKENDS_DIR}/imgui_impl_opengl3.cpp
    )
    list(APPEND VIEWER_SOURCES ${IMGUI_SOURCES})
    set(IMGUI_FOUND ON)
endif()

# Prefer modern OpenGL target
find_package(OpenGL REQUIRED)

# Try to locate GLFW: prefer package config (vcpkg/debug), otherwise try to find a library
find_package(glfw3 CONFIG QUIET)

# Try to locate GLAD (loader) the same way - vcpkg provides a CMake target for glad
find_package(glad CONFIG QUIET)

# Prefer common imported target names that package configs (including vcpkg)
# may create. Check several variants used by different packages.
if(TARGET glfw)
    set(GLFW_LINK_LIB glfw)
elseif(TARGET glfw3)
    set(GLFW_LINK_LIB glfw3)
elseif(TARGET glfw::glfw)
    set(GLFW_LINK_LIB glfw::glfw)
elseif(TARGET glfw3::glfw)
    set(GLFW_LINK_LIB glfw3::glfw)
else()
    # Fall back to searching for a raw library name on the system
    find_library(GLFW_LIB NAMES glfw3 glfw)
    if(GLFW_LIB)
        set(GLFW_LINK_LIB ${GLFW_LIB})
    else()
        set(GLFW_LINK_LIB "")
    endif()
endif()

# Detect glad target / library (so <glad/glad.h> is available at compile time)
if(TARGET glad::glad)
    set(GLAD_LINK_LIB glad::glad)
elseif(TARGET glad)
    set(GLAD_LINK_LIB glad)
else()
    find_library(GLAD_LIB NAMES glad)
    if(GLAD_LIB)
        set(GLAD_LINK_LIB ${GLAD_LIB})
    else()
        set(GLAD_LINK_LIB "")
    endif()
endif()

# Default: enable viewer only if both ImGui sources and a GLFW library were found
if(IMGUI_FOUND AND GLFW_LINK_LIB AND GLAD_LINK_LIB)
    set(default_build_viewer ON)
else()
    set(default_build_viewer OFF)
endif()

option(BUILD_VIEWER "Build the OpenGL/ImGui viewer (requires GLFW + ImGui)" ${default_build_viewer})

if(BUILD_VIEWER)
    add_executable(viewer ${VIEWER_SOURCES})
    target_include_directories(viewer PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/external/imgui
        ${IMGUI_BACKENDS_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/external/glfw/include
    )

    # Propagate include directories from imported targets (if available)
    set(VIEWER_ADDITIONAL_INCLUDES "")
    if(TARGET glfw::glfw)
        get_target_property(_glfw_inc glfw::glfw INTERFACE_INCLUDE_DIRECTORIES)
        if(_glfw_inc)
            list(APPEND VIEWER_ADDITIONAL_INCLUDES ${_glfw_inc})
        endif()
    elseif(TARGET glfw3::glfw)
        get_target_property(_glfw_inc glfw3::glfw INTERFACE_INCLUDE_DIRECTORIES)
        if(_glfw_inc)
            list(APPEND VIEWER_ADDITIONAL_INCLUDES ${_glfw_inc})
        endif()
    elseif(TARGET glfw3)
        get_target_property(_glfw_inc glfw3 INTERFACE_INCLUDE_DIRECTORIES)
        if(_glfw_inc)
            list(APPEND VIEWER_ADDITIONAL_INCLUDES ${_glfw_inc})
        endif()
    elseif(TARGET glfw)
        get_target_property(_glfw_inc glfw INTERFACE_INCLUDE_DIRECTORIES)
        if(_glfw_inc)
            list(APPEND VIEWER_ADDITIONAL_INCLUDES ${_glfw_inc})
        endif()
    endif()

    if(TARGET glad::glad)
        get_target_property(_glad_inc glad::glad INTERFACE_INCLUDE_DIRECTORIES)
        if(_glad_inc)
            list(APPEND VIEWER_ADDITIONAL_INCLUDES ${_glad_inc})
        endif()
    elseif(TARGET glad)
        get_target_property(_glad_inc glad INTERFACE_INCLUDE_DIRECTORIES)
        if(_glad_inc)
            list(APPEND VIEWER_ADDITIONAL_INCLUDES ${_glad_inc})
        endif()
    endif()

    if(VIEWER_ADDITIONAL_INCLUDES)
        target_include_directories(viewer PRIVATE ${VIEWER_ADDITIONAL_INCLUDES})
    endif()

    # Force compile-time flags matching viewer.cpp checks so the full viewer is compiled
    if(GLFW_LINK_LIB)
        target_compile_definitions(viewer PRIVATE HAS_GLFW=1)
    endif()
    if(IMGUI_FOUND)
        target_compile_definitions(viewer PRIVATE HAS_IMGUI=1)
    endif()
    if(GLAD_LINK_LIB)
        target_compile_definitions(viewer PRIVATE HAS_GLAD=1)
    endif()

    # Link GLFW (either imported target or raw library) and OpenGL
    if(TARGET glfw)
        target_link_libraries(viewer PRIVATE glfw OpenGL::GL)
    elseif(GLFW_LINK_LIB)
        target_link_libraries(viewer PRIVATE ${GLFW_LINK_LIB} OpenGL::GL)
    else()
        message(FATAL_ERROR "BUILD_VIEWER requested but GLFW library not found. Install GLFW (e.g. via vcpkg) or provide external/glfw.")
    endif()

    # Link GLAD if found (vcpkg/glad provides an imported target or a library)
    if(GLAD_LINK_LIB)
        target_link_libraries(viewer PRIVATE ${GLAD_LINK_LIB})
    endif()
else()
    message(STATUS "Viewer not built: missing ImGui or GLFW. To enable, put ImGui under external/imgui and install GLFW (vcpkg), or set -DBUILD_VIEWER=ON to force build.")
endif()
