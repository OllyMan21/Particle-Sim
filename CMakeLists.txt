cmake_minimum_required(VERSION 3.10.0)
project(ParticleSim VERSION 0.1.0 LANGUAGES C CXX)

find_package(SFML 3 REQUIRED COMPONENTS Graphics)

file(GLOB SOURCES "src/*.cpp" "src/*.hpp")

add_executable(ParticleSim ${SOURCES})

target_link_libraries(ParticleSim PRIVATE SFML::Graphics)