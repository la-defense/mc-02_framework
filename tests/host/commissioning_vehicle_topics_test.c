/** @file commissioning_vehicle_topics_test.c
 * @brief 用生产目录和消息中心确认整车两组命令、反馈均能登记；发射和视觉仍不可用。
 */
#include "topics/robot_topics.h"
#include "message_center.h"
#include "platform_sync.h"
#include <stdio.h>
#include <stdlib.h>
#define REQUIRE(x) do {if (!(x)) {fprintf(stderr, "line %d: %s\n", __LINE__, #x); exit(1);}} while (0)
uint32_t PlatformTimeNowMs(void) {return 1000u;}
void PlatformTaskCriticalEnter(void) {}
void PlatformTaskCriticalExit(void) {}
int main(void)
{
    REQUIRE(RobotTopicsInit());
    REQUIRE(MessagePublisherRegister(ROBOT_TOPIC_CHASSIS_COMMAND, ROBOT_TOPIC_ENDPOINT_COMMAND) != NULL);
    REQUIRE(MessageSubscriberRegister(ROBOT_TOPIC_CHASSIS_COMMAND, ROBOT_TOPIC_ENDPOINT_CHASSIS) != NULL);
    REQUIRE(MessagePublisherRegister(ROBOT_TOPIC_GIMBAL_COMMAND, ROBOT_TOPIC_ENDPOINT_COMMAND) != NULL);
    REQUIRE(MessageSubscriberRegister(ROBOT_TOPIC_GIMBAL_COMMAND, ROBOT_TOPIC_ENDPOINT_GIMBAL) != NULL);
    REQUIRE(MessagePublisherRegister(ROBOT_TOPIC_GIMBAL_FEEDBACK, ROBOT_TOPIC_ENDPOINT_GIMBAL) != NULL);
    REQUIRE(MessageSubscriberRegister(ROBOT_TOPIC_GIMBAL_FEEDBACK, ROBOT_TOPIC_ENDPOINT_COMMAND) != NULL);
    MessageTopicDescriptor_t descriptor;
    REQUIRE(MessageTopicGetDescriptor(ROBOT_TOPIC_SHOOT_COMMAND, &descriptor) != MESSAGE_OK);
    REQUIRE(MessageTopicGetDescriptor(ROBOT_TOPIC_VISION_AIM, &descriptor) != MESSAGE_OK);
    return 0;
}
