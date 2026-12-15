cmake_minimum_required(VERSION 3.20)

if(NOT BOARD)
    set(BOARD native_sim/native/64)
endif()

get_filename_component(app_root "../.." ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
set(SHOOTER_SIM_MODULES_DIR "${app_root}/breeze-modules" CACHE PATH
    "Breeze modules checkout containing the module used by this simulation")
if(NOT EXISTS "${SHOOTER_SIM_MODULES_DIR}/modules/shooter/inc/breeze/shooter/module.hpp")
    message(FATAL_ERROR "Set SHOOTER_SIM_MODULES_DIR to the breeze-modules shooter checkout")
endif()

list(APPEND ZEPHYR_EXTRA_MODULES
    "${app_root}/algo"
    "${app_root}/ramenx"
    "${SHOOTER_SIM_MODULES_DIR}"
)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(breeze_shooter_sim)

if(NOT CONFIG_BOARD_NATIVE_SIM)
    message(FATAL_ERROR "The shooter simulation requires the native_sim board")
endif()

target_sources(app PRIVATE main.cpp)
target_include_directories(app PRIVATE "${app_root}/src")
target_link_libraries(app PRIVATE breeze_shooter)
