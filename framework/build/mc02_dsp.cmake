# 固定 DSP 最小源码清单，供固件和主机复用；不下载文件、不搜索旧预编译库。
set(MC02_DSP_ROOT "${CMAKE_CURRENT_LIST_DIR}/../platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0")
set(MC02_TRIG_INTERFACE_DIR "${CMAKE_CURRENT_LIST_DIR}/../modules/algorithm")
set(MC02_DSP_SOURCES
  ${MC02_DSP_ROOT}/Source/MatrixFunctions/arm_mat_init_f32.c # 绑定矩阵尺寸与数据地址。
  ${MC02_DSP_ROOT}/Source/MatrixFunctions/arm_mat_add_f32.c # 矩阵逐项相加。
  ${MC02_DSP_ROOT}/Source/MatrixFunctions/arm_mat_sub_f32.c # 矩阵逐项相减。
  ${MC02_DSP_ROOT}/Source/MatrixFunctions/arm_mat_mult_f32.c # 矩阵乘法。
  ${MC02_DSP_ROOT}/Source/MatrixFunctions/arm_mat_trans_f32.c # 矩阵转置。
  ${MC02_DSP_ROOT}/Source/MatrixFunctions/arm_mat_inverse_f32.c # 浮点方阵求逆。
  ${MC02_DSP_ROOT}/Source/FastMathFunctions/arm_sin_f32.c # 查表计算正弦。
  ${MC02_DSP_ROOT}/Source/FastMathFunctions/arm_cos_f32.c # 查表计算余弦。
  ${MC02_DSP_ROOT}/Source/CommonTables/arm_common_tables.c) # 提供三角函数表。

# host 为真时使用该版本自带的 GCC 可移植分支，仅相关测试继承头文件所需宏。
function(mc02_add_dsp target host)
  add_library(${target} STATIC ${MC02_DSP_SOURCES}
    ${MC02_TRIG_INTERFACE_DIR}/backends/cmsis/fast_trig_cmsis.c # 三角函数中立接口的 CMSIS 后端。
    ${MC02_TRIG_INTERFACE_DIR}/backends/cmsis/dsp_matrix.c) # 矩阵中立接口的 CMSIS 后端。
  target_include_directories(${target} PUBLIC ${MC02_TRIG_INTERFACE_DIR}) # 调用方只继承框架数值接口。
  target_include_directories(${target} PRIVATE ${MC02_DSP_ROOT}/Include) # 厂商头仅供后端编译。
  target_compile_definitions(${target} PRIVATE ARM_MATH_MATRIX_CHECK ARM_DSP_CONFIG_TABLES
    ARM_FAST_ALLOW_TABLES ARM_TABLE_SIN_F32)
  target_compile_options(${target} PRIVATE -fno-fast-math -ffunction-sections -fdata-sections)
  if(host)
    target_compile_definitions(${target} PRIVATE __GNUC_PYTHON__) # 可移植分支宏不泄漏给业务。
  else()
    target_include_directories(${target} PRIVATE ${MC02_DSP_ROOT}/../../../Drivers/CMSIS/Include)
  endif()
endfunction()
