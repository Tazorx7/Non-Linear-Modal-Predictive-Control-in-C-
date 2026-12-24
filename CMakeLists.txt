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
    endif()
endif()
