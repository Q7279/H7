cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME STM32H723-550MHZ-run)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
# PathConfigurator: st-arm-clang 与 CubeMX CMSIS 的兼容规则
include("${CMAKE_CURRENT_LIST_DIR}/cmake/PathConfiguratorCompilerCompat.cmake")

add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # 用户模块（BSP/App）
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Board/board.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Board/bsp_delay.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Selftest/selftest.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Debug/dbg.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Debug/dbg_cmd.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/app.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/CtrlTick/ctrl_tick.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Mecanum/mecanum.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Nav/nav_global.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Nav/nav.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Nav/nav_slip.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Nav/nav_selftest.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Mission/mission_waypoints.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Mission/mission_taskcode.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Mission/mission_motion.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Mission/mission.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Mission/mission_selftest.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Mission/mission_demo.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Actuator/actuator.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Servo/servo.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Pose/pose_link.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Vision/vision_link.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/ZDT/zdt_protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/ZDT/zdt_cmd.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/ZDT/zdt_angle_poll.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/ZDT/zdt_bus_test.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/ZDT/zdt_speed_test.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/ZDT/zdt_gan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Jixiebi/quanliucheng.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Jixiebi/dipan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Jixiebi/jiazhua.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Zhuangpan/zhuangpan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Shijue/shijue.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../Core/Src/usart.c
    # HAL 模块源（550 工程生成列表未包含 UART/SPI）
    ${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Board
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Selftest
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Debug
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Debug
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Servo
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Pose
    ${CMAKE_CURRENT_SOURCE_DIR}/../BSP/Vision
    ${CMAKE_CURRENT_SOURCE_DIR}/../App
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/ZDT
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/CtrlTick
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Mecanum
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Nav
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Mission
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Actuator
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Arm
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Jixiebi
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Zhuangpan
    ${CMAKE_CURRENT_SOURCE_DIR}/../App/Shijue
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
