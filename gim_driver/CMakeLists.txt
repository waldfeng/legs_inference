cmake_minimum_required(VERSION 3.20)

project(gim_driver LANGUAGES CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_CXX_STANDARD_REQUIRED ON)

set( CMAKE_CXX_FLAGS "-std=c++20" )

set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ./lib/)
SET(EXECUTABLE_OUTPUT_PATH ./) 

include_directories(  
    include
    include/yaml-cpp
    include/driver
    ${EIGEN3_INCLUDE_DIRS}
)

link_directories(
    ./lib/
)

add_library(actuator_driver SHARED
src/driver/can_driver.cpp
src/driver/actuator_driver.cpp
src/driver/plan.cpp
src/utils.cpp
)

add_executable(${CMAKE_PROJECT_NAME}
src/main.cpp
)

target_link_libraries(actuator_driver libyaml-cpp.so libboost_thread.so.1.74.0 rt dl )
target_link_libraries(${CMAKE_PROJECT_NAME} actuator_driver )
 