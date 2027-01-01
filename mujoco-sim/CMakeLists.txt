cmake_minimum_required(VERSION 3.20)
project(evader_mujoco_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# MuJoCo: use CMake config if installed, otherwise locate headers/lib from release tarball
find_package(mujoco QUIET)
if(NOT TARGET mujoco::mujoco)
    find_path(MUJOCO_INCLUDE_DIR NAMES mujoco/mujoco.h
        HINTS "${MUJOCO_DIR}" ENV MUJOCO_DIR
        PATH_SUFFIXES include
        REQUIRED
    )
    find_library(MUJOCO_LIBRARY NAMES mujoco
        HINTS "${MUJOCO_DIR}" ENV MUJOCO_DIR
        PATH_SUFFIXES lib lib64
        REQUIRED
    )
    add_library(mujoco::mujoco UNKNOWN IMPORTED)
    set_target_properties(mujoco::mujoco PROPERTIES
        IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}"
    )
endif()

add_library(ap_json_bridge STATIC
    src/ap_json_bridge.cpp
)
target_include_directories(ap_json_bridge PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_options(ap_json_bridge PRIVATE -Wall -Wextra -Wpedantic)

add_executable(mujoco_sim
    src/main.cpp
    src/terrain_hooks.cpp
    src/vehicle_models.cpp
)
target_include_directories(mujoco_sim PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(mujoco_sim PRIVATE
    ap_json_bridge
    mujoco::mujoco
)
target_compile_options(mujoco_sim PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_executable(test_ap_json_bridge tests/test_ap_json_bridge.cpp)
target_link_libraries(test_ap_json_bridge PRIVATE ap_json_bridge)
target_compile_options(test_ap_json_bridge PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME test_ap_json_bridge COMMAND test_ap_json_bridge)
