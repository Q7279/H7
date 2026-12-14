# PathConfigurator: STM32CubeMX/CMSIS 与 st-arm-clang 的兼容规则。
# Clang 为兼容 GCC 定义 __GNUC__，但不支持 CMSIS 使用的 optimize("Os") 属性。
# 不修改 CubeMX 生成的 CMSIS 文件；仅对 Clang 关闭该兼容性警告。
if(CMAKE_C_COMPILER_ID STREQUAL "Clang")
  add_compile_options(-Wno-unknown-attributes)
endif()
