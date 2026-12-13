# ros2godot GDExtension modules.
#
#   cmake -S . -B build/template_debug -G Ninja -DGODOTCPP_TARGET=template_debug
#   cmake --build build/template_debug
#
# Or simply `pixi run build` / `pixi run build-release`.
# Libraries are written to addons/ros2godot/bin/ as
# lib<module>.<platform>.<target>.<arch>.so, matching the .gdextension files.
cmake_minimum_required(VERSION 3.28)

project(ros2godot LANGUAGES CXX)

# ---------------------------------------------------------------------------
# godot-cpp
# ---------------------------------------------------------------------------
# These are godot-cpp's own cache options; defining them here first sets the
# project defaults while still allowing -D overrides on the command line.
set(GODOTCPP_API_VERSION "4.7" CACHE STRING "Godot API version targeted by godot-cpp")
set(GODOTCPP_TARGET "template_debug" CACHE STRING "template_debug | template_release | editor")
set(GODOTCPP_SYSTEM_HEADERS ON CACHE BOOL "Expose godot-cpp headers as SYSTEM (silences their warnings)")

set(GODOT_CPP_COMMIT "c83a65144f01ad65b4fbbca76f1a4108d2fca1f2"
    CACHE STRING "godot-cpp commit fetched when GODOT_CPP_PATH is not set")
set(GODOT_CPP_PATH "$ENV{GODOT_CPP_PATH}"
    CACHE PATH "Optional local godot-cpp checkout (must match GODOTCPP_API_VERSION)")

if(GODOT_CPP_PATH)
    if(NOT EXISTS "${GODOT_CPP_PATH}/CMakeLists.txt")
        message(FATAL_ERROR "GODOT_CPP_PATH does not contain a godot-cpp checkout: ${GODOT_CPP_PATH}")
    endif()
    message(STATUS "Using local godot-cpp: ${GODOT_CPP_PATH}")
    add_subdirectory("${GODOT_CPP_PATH}" "${CMAKE_BINARY_DIR}/godot-cpp" EXCLUDE_FROM_ALL SYSTEM)
else()
    include(FetchContent)
    FetchContent_Declare(
        godot-cpp
        GIT_REPOSITORY https://github.com/godotengine/godot-cpp.git
        GIT_TAG ${GODOT_CPP_COMMIT}
        GIT_PROGRESS ON
        EXCLUDE_FROM_ALL
        SYSTEM
    )
    FetchContent_MakeAvailable(godot-cpp)
endif()

# Keep the Godot editor from scanning build trees placed inside the project.
file(WRITE "${CMAKE_BINARY_DIR}/.gdignore" "")

# ---------------------------------------------------------------------------
# Extension modules: one shared library per directory in src/ (except common/).
# Each has a matching addons/ros2godot/<module>.gdextension descriptor.
# ---------------------------------------------------------------------------
set(ROS2GODOT_ALL_MODULES camera_sensor channel imu_sensor lidar_sensor rocket_dynamics tf)
set(ROS2GODOT_MODULES ""
    CACHE STRING "Semicolon-separated list of modules to build (empty = all)")
# Build trees configured before the channel module existed cached the old full list
# explicitly; treat it as "all" so new modules are picked up.
if(ROS2GODOT_MODULES STREQUAL "camera_sensor;imu_sensor;lidar_sensor;tf")
    set(ROS2GODOT_MODULES "" CACHE STRING "Semicolon-separated list of modules to build (empty = all)" FORCE)
endif()
set(ros2godot_modules "${ROS2GODOT_MODULES}")
if(NOT ros2godot_modules)
    set(ros2godot_modules "${ROS2GODOT_ALL_MODULES}")
endif()
set(ROS2GODOT_OUTPUT_DIR "${PROJECT_SOURCE_DIR}/addons/ros2godot/bin"
    CACHE PATH "Where the extension libraries are written")

get_target_property(GODOTCPP_SUFFIX godot::cpp GODOTCPP_SUFFIX)

foreach(module IN LISTS ros2godot_modules)
    if(NOT module IN_LIST ROS2GODOT_ALL_MODULES)
        message(FATAL_ERROR "Unknown module '${module}'. Available: ${ROS2GODOT_ALL_MODULES}")
    endif()

    file(GLOB module_sources CONFIGURE_DEPENDS "${PROJECT_SOURCE_DIR}/src/${module}/*.cpp")
    add_library(${module} SHARED ${module_sources})
    target_include_directories(${module} PRIVATE "${PROJECT_SOURCE_DIR}/src")
    target_link_libraries(${module} PRIVATE godot::cpp)
    target_compile_options(${module} PRIVATE -Wall -Wextra)
    set_target_properties(${module} PROPERTIES
        CXX_STANDARD 17
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF
        CXX_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON
        OUTPUT_NAME "${module}${GODOTCPP_SUFFIX}"
        LIBRARY_OUTPUT_DIRECTORY "$<1:${ROS2GODOT_OUTPUT_DIR}>"
    )
endforeach()

# ---------------------------------------------------------------------------
# IPC tests (no Godot needed): pixi run test-ipc
# ---------------------------------------------------------------------------
option(ROS2GODOT_BUILD_TESTS "Build the shared-memory IPC test programs" OFF)
if(ROS2GODOT_BUILD_TESTS)
    add_executable(channel_ipc_test "${PROJECT_SOURCE_DIR}/src/tests/channel_ipc_test.cpp")
    target_include_directories(channel_ipc_test PRIVATE "${PROJECT_SOURCE_DIR}/src")
    target_compile_options(channel_ipc_test PRIVATE -Wall -Wextra)
    set_target_properties(channel_ipc_test PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
    find_package(Threads REQUIRED)
    target_link_libraries(channel_ipc_test PRIVATE Threads::Threads rt)
endif()
