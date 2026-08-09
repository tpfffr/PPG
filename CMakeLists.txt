cmake_minimum_required(VERSION 3.20.0)

# 1. Tell Zephyr about the custom YAML binding we made
list(APPEND dts_root ${CMAKE_CURRENT_SOURCE_DIR})

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(PPG)

# 2. Compile all the driver files
target_sources(app PRIVATE
    src/main.c
    src/event_log.c
    # src/max32664_fw.h
    src/ble.c
    src/mlx90632_zephyr.c
    lib/mlx90632.c
    lib/mlx90632_extended_meas.c
    src/max32664c.c
    src/max32664c_init.c
    src/max32664c_worker.c
    src/max32664c_interrupt.c
    src/max32664c_acc.c
    src/max32664c_bl.c
)

target_include_directories(app PRIVATE
    lib
)
