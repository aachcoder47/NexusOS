cmake_minimum_required(VERSION 3.20)
project(nexus_edge VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(NEXUS_BUILD_VIZ "Build Dear ImGui + OpenGL 3.3 side-by-side benchmark visualizer" OFF)
option(NEXUS_BUILD_TESTS "Build native C/C++ unit tests" ON)
option(NEXUS_ENABLE_ROS2 "Enable native rclcpp ROS 2 adapter hooks" OFF)

# Export all symbols cleanly for shared library consumers
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(MSVC)
    add_compile_options(/W4 /O2 /EHsc /D_CRT_SECURE_NO_WARNINGS)
else()
    add_compile_options(-Wall -Wextra -Wpedantic -O3)
    # Strip symbols in Release to keep binary footprint well under 5 MB
    set(CMAKE_EXE_LINKER_FLAGS_RELEASE "${CMAKE_EXE_LINKER_FLAGS_RELEASE} -s")
    set(CMAKE_SHARED_LINKER_FLAGS_RELEASE "${CMAKE_SHARED_LINKER_FLAGS_RELEASE} -s")
endif()

# ---------------------------------------------------------------------------
# 1. Core Shared Library: libnexus_edge.so / nexus_edge.dll
# ---------------------------------------------------------------------------
set(NEXUS_CORE_SOURCES
    src/core/runtime.cpp
    src/core/sat3d.cpp
    src/core/tiebreak.cpp
    src/net/shm_ring.cpp
    src/net/udp_transport.cpp
    src/net/jitter_sim.cpp
    src/bridges/ros2_adapter.cpp
    src/bridges/vda5050_adapter.cpp
    src/bridges/modbus_plc_adapter.cpp
)

add_library(nexus_edge SHARED ${NEXUS_CORE_SOURCES})
target_include_directories(nexus_edge
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
        $<INSTALL_INTERFACE:include>
)
target_compile_definitions(nexus_edge PRIVATE NEXUS_EXPORTS)

if(WIN32)
    target_link_libraries(nexus_edge PRIVATE ws2_32)
else()
    target_link_libraries(nexus_edge PRIVATE pthread rt m)
endif()

if(NEXUS_ENABLE_ROS2)
    target_compile_definitions(nexus_edge PUBLIC NEXUS_WITH_ROS2=1)
endif()

set_target_properties(nexus_edge PROPERTIES
    OUTPUT_NAME "nexus_edge"
    VERSION ${PROJECT_VERSION}
    SOVERSION 1
)

# Also provide a static archive for standalone node/benchmark linking
add_library(nexus_edge_static STATIC ${NEXUS_CORE_SOURCES})
target_include_directories(nexus_edge_static
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_definitions(nexus_edge_static PUBLIC NEXUS_STATIC)
if(WIN32)
    target_link_libraries(nexus_edge_static PRIVATE ws2_32)
else()
    target_link_libraries(nexus_edge_static PRIVATE pthread rt m)
endif()

# ---------------------------------------------------------------------------
# 2. Standalone Edge Node Daemon: nexus_edge_node
# ---------------------------------------------------------------------------
add_executable(nexus_edge_node src/core/edge_node_main.cpp)
target_link_libraries(nexus_edge_node PRIVATE nexus_edge_static)

# ---------------------------------------------------------------------------
# 3. Headless 20-Robot Narrow-Aisle Benchmark: nexus_benchmark_sim
# ---------------------------------------------------------------------------
add_executable(nexus_benchmark_sim benchmarks/aisle_benchmark.cpp)
target_link_libraries(nexus_benchmark_sim PRIVATE nexus_edge_static)

# ---------------------------------------------------------------------------
# 4. Native C/C++ Unit Tests: nexus_core_tests
# ---------------------------------------------------------------------------
if(NEXUS_BUILD_TESTS)
    enable_testing()
    add_executable(nexus_core_tests benchmarks/test_nexus_core.cpp)
    target_link_libraries(nexus_core_tests PRIVATE nexus_edge_static)
    add_test(NAME NexusCoreTests COMMAND nexus_core_tests)
endif()

# ---------------------------------------------------------------------------
# 5. Dear ImGui + OpenGL 3.3 Side-by-Side Visualizer: nexus_benchmark_viz
# ---------------------------------------------------------------------------
if(NEXUS_BUILD_VIZ)
    include(FetchContent)
    find_package(OpenGL REQUIRED)

    # Prefer local third_party/glfw and third_party/imgui if present; otherwise FetchContent
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/glfw/CMakeLists.txt")
        add_subdirectory(third_party/glfw)
    else()
        FetchContent_Declare(
            glfw
            GIT_REPOSITORY https://github.com/glfw/glfw.git
            GIT_TAG        3.4
            GIT_SHALLOW    TRUE
        )
        set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(glfw)
    endif()

    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui/imgui.h")
        set(IMGUI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui")
    else()
        FetchContent_Declare(
            imgui
            GIT_REPOSITORY https://github.com/ocornut/imgui.git
            GIT_TAG        v1.91.5
            GIT_SHALLOW    TRUE
        )
        FetchContent_MakeAvailable(imgui)
        set(IMGUI_DIR "${imgui_SOURCE_DIR}")
    endif()

    add_library(imgui_gl3 STATIC
        ${IMGUI_DIR}/imgui.cpp
        ${IMGUI_DIR}/imgui_draw.cpp
        ${IMGUI_DIR}/imgui_tables.cpp
        ${IMGUI_DIR}/imgui_widgets.cpp
        ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
        ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
    )
    target_include_directories(imgui_gl3 PUBLIC ${IMGUI_DIR} ${IMGUI_DIR}/backends)
    target_link_libraries(imgui_gl3 PUBLIC glfw OpenGL::GL)

    add_executable(nexus_benchmark_viz
        src/viz/imgui_benchmark_viz.cpp
        benchmarks/aisle_sim_core.hpp
    )
    target_include_directories(nexus_benchmark_viz PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_CURRENT_SOURCE_DIR}/benchmarks
    )
    target_link_libraries(nexus_benchmark_viz PRIVATE nexus_edge_static imgui_gl3 OpenGL::GL)
endif()
