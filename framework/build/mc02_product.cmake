# 产品信息来自当前源码树，不根据分支名或旧 CMake 缓存选择车型。
get_filename_component(MC02_REPO_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(mc02_product_file "${MC02_REPO_ROOT}/vehicle/product.json")
set(mc02_product_check "${MC02_REPO_ROOT}/tools/workflow/check_product_layout.py")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${mc02_product_file}" "${mc02_product_check}" "${MC02_REPO_ROOT}/tools/workflow/branch_policy.py")
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND "${Python3_EXECUTABLE}" -B "${mc02_product_check}"
    --root "${MC02_REPO_ROOT}" --identity-only RESULT_VARIABLE status)
if(NOT status STREQUAL "0")
    message(FATAL_ERROR "Invalid vehicle/product.json or missing active configuration")
endif()

file(READ "${mc02_product_file}" MC02_PRODUCT_JSON)
string(JSON MC02_PRODUCT_CONFIGURED GET "${MC02_PRODUCT_JSON}" configured)
string(JSON MC02_PRODUCT_NAME GET "${MC02_PRODUCT_JSON}" product)
string(JSON MC02_PRODUCT_BOARD GET "${MC02_PRODUCT_JSON}" board)
string(JSON MC02_PRODUCT_ROLE GET "${MC02_PRODUCT_JSON}" role)
if(MC02_PRODUCT_CONFIGURED)
    # 仅允许当前产品目录。-D 传入测试夹具或不同板型必须失败，不能偷偷覆盖。
    set(mc02_expected_dir "vehicle/${MC02_PRODUCT_NAME}_robot")
    if(DEFINED MC02_VEHICLE_CONFIG_SOURCE_DIR AND NOT MC02_VEHICLE_CONFIG_SOURCE_DIR STREQUAL mc02_expected_dir)
        message(FATAL_ERROR "Vehicle config override is forbidden: ${MC02_VEHICLE_CONFIG_SOURCE_DIR}")
    endif()
    set(MC02_VEHICLE_CONFIG_SOURCE_DIR "${mc02_expected_dir}")
endif()
