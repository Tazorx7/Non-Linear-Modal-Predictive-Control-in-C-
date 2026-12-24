cmake_minimum_required(VERSION 3.20)

project(nmpc_drone VERSION 0.1.0 LANGUAGES CXX)

include(CTest)

add_library(nmpc_core
    src/input_validation.cpp
)
target_include_directories(nmpc_core PUBLIC include)
target_compile_features(nmpc_core PUBLIC cxx_std_20)

add_executable(nmpc_app app/main.cpp)
target_link_libraries(nmpc_app PRIVATE nmpc_core)

option(NMPC_ENABLE_ACADOS "Build the acados-backed controller" OFF)
set(
    NMPC_ACADOS_GENERATED_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/build/generated/obstacle_avoidance"
    CACHE PATH "Directory containing the generated acados solver"
)

if(BUILD_TESTING)
    add_executable(nmpc_core_tests tests/input_validation_test.cpp)
    target_link_libraries(nmpc_core_tests PRIVATE nmpc_core)
    add_test(NAME nmpc_core_tests COMMAND nmpc_core_tests)
endif()

option(NMPC_ENABLE_MAVLINK "Build the loopback POSIX UDP MAVLink adapter" OFF)
if(NMPC_ENABLE_MAVLINK)
    include(FetchContent)
    FetchContent_Declare(
        mavlink_c_library_v2
        GIT_REPOSITORY https://github.com/mavlink/c_library_v2.git
        GIT_TAG ab99df59c2f731e4c9bc799ffedfeca564ed9b2c
    )
    FetchContent_MakeAvailable(mavlink_c_library_v2)

    add_library(nmpc_mavlink src/mavlink_udp_transport.cpp)
    target_include_directories(nmpc_mavlink PUBLIC include)
    target_include_directories(nmpc_mavlink
        SYSTEM PRIVATE "${mavlink_c_library_v2_SOURCE_DIR}"
    )
    target_compile_features(nmpc_mavlink PUBLIC cxx_std_20)

    if(BUILD_TESTING)
        add_executable(nmpc_mavlink_udp_transport_tests
            tests/mavlink_udp_transport_test.cpp
        )
        target_include_directories(nmpc_mavlink_udp_transport_tests
            SYSTEM PRIVATE "${mavlink_c_library_v2_SOURCE_DIR}"
        )
        target_link_libraries(nmpc_mavlink_udp_transport_tests
            PRIVATE nmpc_mavlink
        )
        add_test(NAME nmpc_mavlink_udp_transport_tests
                 COMMAND nmpc_mavlink_udp_transport_tests)
    endif()
endif()

if(NMPC_ENABLE_ACADOS)
    set(NMPC_ACADOS_CONFIG "${NMPC_ACADOS_GENERATED_DIR}/nmpc_solver.cmake")
    if(NOT EXISTS "${NMPC_ACADOS_CONFIG}")
        message(FATAL_ERROR
            "Generated solver metadata not found. Run "
            "python3.12 tools/acados_codegen/run_prototype.py first."
        )
    endif()
    include("${NMPC_ACADOS_CONFIG}")

    foreach(
        required_file
        "${NMPC_ACADOS_SOLVER_LIBRARY}"
        "${NMPC_ACADOS_INSTALL_DIR}/lib/libacados.so"
        "${NMPC_ACADOS_INSTALL_DIR}/lib/libhpipm.so"
        "${NMPC_ACADOS_INSTALL_DIR}/lib/libblasfeo.so"
    )
        if(NOT EXISTS "${required_file}")
            message(FATAL_ERROR "Required acados file not found: ${required_file}")
        endif()
    endforeach()

    add_library(nmpc_acados src/acados_controller.cpp)
    target_include_directories(nmpc_acados
        PUBLIC include
        PRIVATE
            "${NMPC_ACADOS_GENERATED_DIR}"
            "${NMPC_ACADOS_INSTALL_DIR}/include"
            "${NMPC_ACADOS_INSTALL_DIR}/include/blasfeo/include"
            "${NMPC_ACADOS_INSTALL_DIR}/include/hpipm/include"
    )
    target_compile_features(nmpc_acados PUBLIC cxx_std_20)
    target_link_libraries(nmpc_acados
        PUBLIC nmpc_core
        PRIVATE
            "${NMPC_ACADOS_SOLVER_LIBRARY}"
            "${NMPC_ACADOS_INSTALL_DIR}/lib/libacados.so"
            "${NMPC_ACADOS_INSTALL_DIR}/lib/libhpipm.so"
            "${NMPC_ACADOS_INSTALL_DIR}/lib/libblasfeo.so"
    )
    target_link_options(nmpc_acados INTERFACE
        "LINKER:-rpath,${NMPC_ACADOS_GENERATED_DIR}"
        "LINKER:-rpath,${NMPC_ACADOS_INSTALL_DIR}/lib"
    )
    set_target_properties(nmpc_acados PROPERTIES
        BUILD_RPATH
            "${NMPC_ACADOS_GENERATED_DIR};${NMPC_ACADOS_INSTALL_DIR}/lib"
    )

    if(BUILD_TESTING)
        add_executable(nmpc_acados_controller_tests
            tests/acados_controller_test.cpp
        )
        target_link_libraries(nmpc_acados_controller_tests PRIVATE nmpc_acados)
        add_test(NAME nmpc_acados_controller_tests
                 COMMAND nmpc_acados_controller_tests)
        set_tests_properties(nmpc_acados_controller_tests PROPERTIES
            ENVIRONMENT
                "LD_LIBRARY_PATH=${NMPC_ACADOS_INSTALL_DIR}/lib"
        )

        add_executable(nmpc_acados_simulation_smoke_tests
            tests/acados_simulation_smoke_test.cpp
        )
        target_include_directories(nmpc_acados_simulation_smoke_tests SYSTEM
            PRIVATE
                "${NMPC_ACADOS_GENERATED_DIR}"
                "${NMPC_ACADOS_INSTALL_DIR}/include"
                "${NMPC_ACADOS_INSTALL_DIR}/include/blasfeo/include"
                "${NMPC_ACADOS_INSTALL_DIR}/include/hpipm/include"
        )
        target_link_libraries(nmpc_acados_simulation_smoke_tests
            PRIVATE nmpc_acados
        )
        add_test(NAME nmpc_acados_simulation_smoke_tests
                 COMMAND nmpc_acados_simulation_smoke_tests)
        set_tests_properties(nmpc_acados_simulation_smoke_tests PROPERTIES
            ENVIRONMENT
                "LD_LIBRARY_PATH=${NMPC_ACADOS_INSTALL_DIR}/lib"
        )
    endif()
endif()
