cmake_minimum_required(VERSION 3.16)
project(mpcc_ros2 VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ── Dependencies ─────────────────────────────────────────────────────────

find_package(Eigen3 REQUIRED)

# acados (optional — enables full nonlinear solver)
set(ACADOS_INSTALL_DIR "/usr/local/acados" CACHE PATH "acados install prefix")
if(EXISTS "${ACADOS_INSTALL_DIR}/include/acados/utils/print.h")
    set(ACADOS_FOUND TRUE)
    message(STATUS "acados found at ${ACADOS_INSTALL_DIR}")
else()
    set(ACADOS_FOUND FALSE)
    message(STATUS "acados NOT found — building in fallback (no-solver) mode")
endif()

# ── acados generated solver library (C only) ────────────────────────────

if(ACADOS_FOUND)
    file(GLOB_RECURSE ACADOS_GEN_SRCS
        "${CMAKE_CURRENT_SOURCE_DIR}/acados_codegen/generated/acados_solver_mpcc.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/acados_codegen/generated/mpcc_model/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/acados_codegen/generated/mpcc_cost/*.c"
    )

    if(ACADOS_GEN_SRCS)
        list(LENGTH ACADOS_GEN_SRCS ACADOS_GEN_COUNT)
        message(STATUS "Found ${ACADOS_GEN_COUNT} generated acados sources")

        add_library(mpcc_acados_solver STATIC ${ACADOS_GEN_SRCS})
        set_target_properties(mpcc_acados_solver PROPERTIES
            LINKER_LANGUAGE C
            POSITION_INDEPENDENT_CODE ON
        )
        target_include_directories(mpcc_acados_solver PUBLIC
            ${ACADOS_INSTALL_DIR}/include
            ${ACADOS_INSTALL_DIR}/include/acados
            ${ACADOS_INSTALL_DIR}/include/blasfeo/include
            ${ACADOS_INSTALL_DIR}/include/hpipm/include
            ${CMAKE_CURRENT_SOURCE_DIR}/acados_codegen/generated
        )
        target_link_directories(mpcc_acados_solver PUBLIC ${ACADOS_INSTALL_DIR}/lib)
        target_link_libraries(mpcc_acados_solver PUBLIC acados hpipm blasfeo)
        set(ACADOS_SOLVER_LIB mpcc_acados_solver)
    else()
        message(STATUS "No generated solver sources found — run generate_solver.py first.")
        set(ACADOS_SOLVER_LIB "")
    endif()
endif()

# ── Core library (no ROS2 required) ──────────────────────────────────────

add_library(mpcc_core SHARED
    src/path_handler.cpp
    src/mpcc_controller.cpp
)
target_include_directories(mpcc_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(mpcc_core PUBLIC Eigen3::Eigen)

if(ACADOS_FOUND AND ACADOS_SOLVER_LIB)
    target_compile_definitions(mpcc_core PUBLIC MPCC_ACADOS_GENERATED)
    target_include_directories(mpcc_core PUBLIC
        ${ACADOS_INSTALL_DIR}/include
        ${ACADOS_INSTALL_DIR}/include/acados
        ${ACADOS_INSTALL_DIR}/include/blasfeo/include
        ${ACADOS_INSTALL_DIR}/include/hpipm/include
        ${CMAKE_CURRENT_SOURCE_DIR}/acados_codegen/generated
    )
    target_link_libraries(mpcc_core PUBLIC ${ACADOS_SOLVER_LIB})
endif()

# ── ROS2 node (ament_cmake) ───────────────────────────────────────────────

find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
    find_package(rclcpp REQUIRED)
    find_package(nav_msgs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(visualization_msgs REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(tf2 REQUIRED)
    find_package(tf2_ros REQUIRED)
    find_package(tf2_geometry_msgs REQUIRED)
    find_package(erp42_racing_msgs REQUIRED)

    add_executable(mpcc_node src/main.cpp src/mpcc_node.cpp)
    target_include_directories(mpcc_node PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(mpcc_node mpcc_core)
    ament_target_dependencies(mpcc_node
        rclcpp nav_msgs geometry_msgs visualization_msgs std_msgs
        tf2 tf2_ros tf2_geometry_msgs erp42_racing_msgs
    )

    install(TARGETS mpcc_node mpcc_core
        DESTINATION lib/${PROJECT_NAME}
    )
    install(DIRECTORY include/
        DESTINATION include
    )
    install(DIRECTORY config/ launch/
        DESTINATION share/${PROJECT_NAME}
    )

    ament_package()
endif()

# ── Standalone tests (no ROS2 required) ──────────────────────────────────

option(BUILD_TESTS "Build unit tests" ON)
if(BUILD_TESTS)
    find_package(GTest QUIET)
    if(GTest_FOUND)
        enable_testing()

        add_executable(test_path_handler test/test_path_handler.cpp)
        target_link_libraries(test_path_handler mpcc_core GTest::GTest GTest::Main)
        add_test(NAME test_path_handler COMMAND test_path_handler)

        add_executable(test_integration test/test_integration.cpp)
        target_link_libraries(test_integration mpcc_core GTest::GTest GTest::Main)
        add_test(NAME test_integration COMMAND test_integration)
    else()
        message(STATUS "GTest not found — tests skipped. Install with: apt-get install libgtest-dev")
    endif()
endif()
