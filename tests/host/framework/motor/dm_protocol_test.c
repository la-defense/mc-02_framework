/** @file dm_protocol_test.c
 * @brief 用固定字节验证逐电机量程、端点和失败时保留输出；不连接硬件。
 */
#include "dm_protocol.h"
#include "../../test_check.h"
#include <float.h>
#include <math.h>
#include <string.h>

int main(void)
{
    const DMProtocolRange_t dm8009 = {12.5f,45.0f,54.0f};
    const DMProtocolRange_t legacy = {12.5f,30.0f,10.0f}; // 独立轮腿工程原来的量程，保留作对照。
    const DMProtocolRange_t chassis = {12.5f,45.0f,18.0f}; // 本分支旧入口的原始量程。
    const float requests[] = {0.0f,27.0f,-27.0f,54.0f,-54.0f,FLT_MAX,-FLT_MAX};
    const uint16_t expected[] = {0x7ffu,0xbffu,0x3ffu,0xfffu,0u,0xfffu,0u};
    for (unsigned i=0u; i<7u; ++i) {
        uint8_t frame[8] = {0};
        TEST_CHECK(DMProtocolEncodeTorque(&dm8009, requests[i], frame));
        const uint8_t prefix[] = {0x7f,0xff,0x7f,0xf0,0,0};
        TEST_CHECK(memcmp(frame,prefix,sizeof(prefix))==0);
        TEST_CHECK((((uint16_t)frame[6]<<8u)|frame[7])==expected[i]);
    }
    uint8_t encoded[8];
    TEST_CHECK(DMProtocolEncodeTorque(&legacy,5.0f,encoded));
    TEST_CHECK(encoded[6]==0x0bu && encoded[7]==0xffu);
    TEST_CHECK(DMProtocolEncodeTorque(&chassis,5.0f,encoded));
    TEST_CHECK(encoded[6]==0x0au && encoded[7]==0x38u);
    TEST_CHECK(DMProtocolEncodeTorque(&dm8009,5.0f,encoded));
    TEST_CHECK(encoded[6]==0x08u && encoded[7]==0xbdu);
    const uint8_t maximum[] = {0x13,0xff,0xff,0xff,0xff,0xff,25,26};
    const uint8_t minimum[] = {0x03,0,0,0,0,0,25,26};
    DMProtocolFeedback_t feedback;
    TEST_CHECK(DMProtocolDecodeFeedback(&dm8009,maximum,8u,&feedback));
    TEST_CHECK(feedback.position==12.5f && feedback.velocity==45.0f && feedback.torque==54.0f);
    TEST_CHECK(feedback.state==1u && feedback.motor_id==3u && feedback.rotor_temperature==26u);
    TEST_CHECK(DMProtocolDecodeFeedback(&legacy,maximum,8u,&feedback));
    TEST_CHECK(feedback.velocity==30.0f && feedback.torque==10.0f);
    TEST_CHECK(DMProtocolDecodeFeedback(&chassis,maximum,8u,&feedback));
    TEST_CHECK(feedback.position==12.5f && feedback.velocity==45.0f && feedback.torque==18.0f);
    TEST_CHECK(DMProtocolDecodeFeedback(&dm8009,minimum,8u,&feedback));
    TEST_CHECK(feedback.position==-12.5f && feedback.velocity==-45.0f && feedback.torque==-54.0f);
    const float invalid[] = {0.0f,-1.0f,NAN,INFINITY,FLT_MAX};
    memset(encoded,0xa5,sizeof(encoded));
    uint8_t before[8]; memcpy(before,encoded,sizeof(before));
    for (unsigned i=0u;i<5u;++i) {
        for (unsigned field=0u;field<3u;++field) {
            DMProtocolRange_t range=dm8009;
            if (field==0u) range.position_max=invalid[i];
            else if (field==1u) range.velocity_max=invalid[i];
            else range.torque_max=invalid[i];
            TEST_CHECK(!DMProtocolRangeIsValid(&range));
            TEST_CHECK(!DMProtocolEncodeTorque(&range,0.0f,encoded));
            TEST_CHECK(memcmp(encoded,before,8u)==0);
            DMProtocolFeedback_t old=feedback;
            TEST_CHECK(!DMProtocolDecodeFeedback(&range,maximum,8u,&feedback));
            TEST_CHECK(memcmp(&old,&feedback,sizeof(old))==0);
        }
    }
    TEST_CHECK(!DMProtocolEncodeTorque(&dm8009,NAN,encoded));
    TEST_CHECK(!DMProtocolEncodeTorque(&dm8009,INFINITY,encoded));
    TEST_CHECK(!DMProtocolEncodeTorque(NULL,0.0f,encoded));
    TEST_CHECK(!DMProtocolEncodeTorque(&dm8009,0.0f,NULL));
    TEST_CHECK(memcmp(encoded,before,8u)==0);
    TEST_CHECK(!DMProtocolDecodeFeedback(&dm8009,maximum,7u,&feedback));
    TEST_CHECK(!DMProtocolDecodeFeedback(&dm8009,maximum,9u,&feedback));
    TEST_CHECK(!DMProtocolDecodeFeedback(&dm8009,NULL,8u,&feedback));
    TEST_CHECK(!DMProtocolDecodeFeedback(&dm8009,maximum,8u,NULL));
    return 0;
}
