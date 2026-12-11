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

if(BUILD_TESTING)
    add_executable(nmpc_core_tests tests/input_validation_test.cpp)
    target_link_libraries(nmpc_core_tests PRIVATE nmpc_core)
    add_test(NAME nmpc_core_tests COMMAND nmpc_core_tests)
endif()
