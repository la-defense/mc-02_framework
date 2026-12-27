# 用匿名管道传递主机内部话题，两个测试各自保留自己的消息中心和电机替身。
# 必须同时检查发布端、订阅端的退出状态，避免前一段失败被最后一个进程掩盖。
execute_process(
    COMMAND "${COMMAND_TEST}" tracking-topic
    COMMAND "${GIMBAL_TEST}" tracking-topic
    TIMEOUT 10
    RESULTS_VARIABLE results)
if(NOT "${results}" STREQUAL "0;0")
    message(FATAL_ERROR "跟踪话题对照失败：${results}")
endif()
