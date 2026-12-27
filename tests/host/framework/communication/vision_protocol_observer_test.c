/** @file vision_protocol_observer_test.c
 * @brief 只读诊断的字段检查、原始期限、断链、回绕和坏CRC行为。
 */
#include "vision_protocol_observer.h"
#include "../../test_check.h"
#include <math.h>
#include <string.h>

static void Received(void *context, const Vision_Recv_s *frame, uint32_t time_ms, uint32_t generation)
{
    VisionProtocolObserverReceive(frame, time_ms, generation, *(uint32_t *)context);
}

int main(void)
{
    VisionProtocolObserverInit();
    TEST_CHECK(vision_protocol_observer.magic == VISION_OBSERVER_MAGIC);
    TEST_CHECK(!vision_protocol_observer.fresh && vision_protocol_observer.sequence == 0u);
    Vision_Recv_s frame = {.head={'S','P'}, .mode=1u, .yaw=1.0f, .pitch=-0.2f};
    for (uint8_t mode=0u; mode<=2u; ++mode) { // 模式仅记录，不触发任何模式切换。
        frame.mode=mode;
        VisionProtocolObserverReceive(&frame, 0u, 7u, 0u);
        TEST_CHECK(vision_protocol_observer.fresh && vision_protocol_observer.sample.mode == mode);
    }
    TEST_CHECK(vision_protocol_observer.accepted_count == 3u);
    VisionProtocolObserverPoll(50u,1u,2u);
    TEST_CHECK(vision_protocol_observer.fresh && vision_protocol_observer.crc_error_count == 2u);
    VisionProtocolObserverPoll(51u,1u,2u);
    TEST_CHECK(!vision_protocol_observer.fresh && vision_protocol_observer.sample.yaw == 0.0f);
    TEST_CHECK(vision_protocol_observer.expired_count == 1u && vision_protocol_observer.last_frame.yaw == 1.0f);
    VisionProtocolObserverPoll(52u,1u,2u);
    TEST_CHECK(vision_protocol_observer.expired_count == 1u); // 同一次失效只累计一次。
    // 所有浮点字段分别注入NaN、无穷大和超范围数；拒绝帧不续期。
    for (unsigned field=0u; field<6u; ++field) {
        for (unsigned kind=0u; kind<3u; ++kind) {
            float values[6]={0}; values[field]=kind==0u ? NAN : kind==1u ? INFINITY : 1000000.0f;
            memcpy(&frame.yaw, values, sizeof(values));
            VisionProtocolObserverReceive(&frame, 100u, 7u, 100u);
            TEST_CHECK(vision_protocol_observer.last_reject_mask != 0u);
            TEST_CHECK(!vision_protocol_observer.fresh && vision_protocol_observer.accepted_count == 3u);
        }
    }
    frame=(Vision_Recv_s){.mode=3u};
    VisionProtocolObserverReceive(&frame,100u,7u,100u);
    TEST_CHECK(vision_protocol_observer.last_reject_mask == VISION_OBSERVER_REJECT_MODE);
    frame.mode=0u;
    VisionProtocolObserverReceive(&frame,100u,7u,151u);
    TEST_CHECK(vision_protocol_observer.last_reject_mask == VISION_OBSERVER_REJECT_AGE);
    VisionProtocolObserverReceive(&frame,UINT32_MAX-20u,8u,5u);
    TEST_CHECK(vision_protocol_observer.fresh);
    VisionProtocolObserverPoll(29u,1u,0u); // 回绕后原数据恰好50ms。
    TEST_CHECK(vision_protocol_observer.fresh);
    VisionProtocolObserverPoll(30u,1u,0u);
    TEST_CHECK(!vision_protocol_observer.fresh);
    VisionProtocolObserverReceive(&frame,100u,8u,100u);
    VisionProtocolObserverPoll(101u,0u,0u);
    TEST_CHECK(!vision_protocol_observer.fresh && vision_protocol_observer.disconnected_count == 1u);
    // 以独立固定字节验证真实流解析器：分包时间取第一块，坏CRC不能续期。
    uint8_t bytes[29]={0x53,0x50}; bytes[27]=0x99; bytes[28]=0x71;
    VisionSPStream_t stream; VisionProtocolStreamReset(&stream);
    uint32_t now=200u, errors=0u;
    TEST_CHECK(VisionProtocolStreamFeed(&stream,bytes,7u,190u,1u,9u,now,Received,&now,&errors));
    TEST_CHECK(VisionProtocolStreamFeed(&stream,bytes+7u,22u,200u,2u,9u,now,Received,&now,&errors));
    TEST_CHECK(vision_protocol_observer.last_accepted_ms == 190u && vision_protocol_observer.fresh);
    const uint32_t accepted=vision_protocol_observer.accepted_count;
    bytes[28]^=1u; now=220u;
    TEST_CHECK(VisionProtocolStreamFeed(&stream,bytes,29u,220u,3u,9u,now,Received,&now,&errors));
    TEST_CHECK(errors == 1u && vision_protocol_observer.accepted_count == accepted);
    VisionProtocolObserverPoll(241u,1u,errors);
    TEST_CHECK(!vision_protocol_observer.fresh && vision_protocol_observer.last_accepted_ms == 190u);
    // ROI e67c4d28原样gimbal_test经Linux伪终端采到的mode1帧，无实体串口。
    const uint8_t upstream[29]={0x53,0x50,0x01,0x00,0x00,0x80,0x3f,0,0,0,0,0,0,0,0,
                                0,0,0,0,0,0,0,0,0,0,0,0,0x34,0xea};
    VisionProtocolStreamReset(&stream); now=300u;
    TEST_CHECK(VisionProtocolStreamFeed(&stream,upstream,sizeof(upstream),300u,1u,10u,
                                        now,Received,&now,&errors));
    TEST_CHECK(vision_protocol_observer.sample.mode == 1u &&
               vision_protocol_observer.sample.yaw == 1.0f &&
               vision_protocol_observer.sample.pitch == 0.0f && errors == 0u);
    TEST_CHECK((vision_protocol_observer.sequence & 1u) == 0u);
    return 0;
}
