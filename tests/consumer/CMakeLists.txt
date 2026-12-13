cmake_minimum_required(VERSION 3.16)
project(fieldfleet_planner_consumer_smoke LANGUAGES CXX)

add_subdirectory(../.. planner)
if(TARGET fieldfleet_planner_tests OR TARGET fieldfleet_planner_example)
    message(FATAL_ERROR "The planner must default to a library-only build as a subproject")
endif()

add_executable(fieldfleet_planner_consumer_smoke ../../examples/route.cpp)
target_link_libraries(fieldfleet_planner_consumer_smoke PRIVATE fieldfleet::planner)
