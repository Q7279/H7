# 仅用于满足 STM32 扩展的工作区检测（该扩展要求工作区根目录直接存在 CMakeLists.txt）。
# 实际工程在 project/，由 project/CMakePresets.json 驱动构建；本文件不参与编译。
# 注意：不要把 project/ 通过 add_subdirectory 引入这里——工具链文件按 CMAKE_SOURCE_DIR
# 定位链接脚本 STM32H723XG_FLASH.ld，根目录没有该文件，从根配置会链接失败。
cmake_minimum_required(VERSION 3.22)
project(STM32H723_550MHZ_run NONE)