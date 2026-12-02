cmake_minimum_required(VERSION 3.16)
project(scenario_runner CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(MAVSDK REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(scenario_runner src/main.cpp)
target_link_libraries(scenario_runner PRIVATE MAVSDK::mavsdk nlohmann_json::nlohmann_json)
target_compile_options(scenario_runner PRIVATE -Wall -Wextra -Werror)
