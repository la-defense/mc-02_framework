/** @file can_tx_queue_portable_test.c
 * @brief 生产共享队列规则与真实异步结果语义；后端只模拟硬件接受/完成，不连接板卡。
 */
#include "can_tx_queue.h"
#include "test_check.h"
static CANTxQueue q;
static int outcome=1;
static unsigned calls;
static uint32_t sent_id;
static uint8_t sent_byte,slot;
static int Start(void *ctx,const CAN_TxFrame_t *f,uint32_t expiry,uint8_t *out)
{
    (void)ctx; (void)expiry;
    calls++; sent_id=f->identifier; sent_byte=f->data[0]; *out=slot;
    return outcome;
}
static uint8_t Deny(void *ctx) { (void)ctx; return 0u; }
static void Init(void)
{
    const CAN_TxBusConfig_t config={16u,800u,1000000u};
    TEST_CHECK(CANTxQueueInit(&q,1u,&config));
    calls=0u; outcome=1; slot=0u;
}
static uint32_t Submit(unsigned count,CAN_TxPriority_t priority,uint32_t now,uint32_t expiry)
{
    uint8_t bytes[8]={42};
    CAN_TxFrame_t frames[13];
    for (unsigned i=0;i<count;++i) frames[i]=(CAN_TxFrame_t){0x501u,CAN_TX_ID_STANDARD,bytes,8u};
    uint32_t id=0u;
    TEST_CHECK(CANTxQueueSubmit(&q,&q,frames,count,priority,now,expiry,&id)==CAN_TX_SUBMIT_ACCEPTED);
    bytes[0]=0u; // 提交后修改输入，后端必须仍读到42。
    return id;
}
static CAN_TxResult_t Result(uint32_t id)
{
    CAN_TxResult_t r;
    TEST_CHECK(CANTxQueueGet(&q,id,&r));
    return r;
}
int main(void)
{
    Init();
    uint32_t id=Submit(6u,CAN_TX_PRIORITY_NORMAL,0u,50u);
    CANTxQueueProcess(&q,0u,Start,NULL,Deny,NULL);
    TEST_CHECK(!calls && Result(id).state==CAN_TX_RESULT_QUEUED);
    for (unsigned i=0u;i<6u;++i) {
        CANTxQueueProcess(&q,i,Start,NULL,NULL,NULL);
        TEST_CHECK(sent_byte==42u && Result(id).accepted_frames==i+1u);
        TEST_CHECK(Result(id).completed_frames==i && Result(id).pending_frames==1u);
        TEST_CHECK(Result(id).state!=CAN_TX_RESULT_COMPLETE); // 硬件接受绝不是完成。
        CANTxQueueNotify(&q,0u,1u,0u);
        CANTxQueueNotify(&q,0u,1u,0u); // 重复通知不能多记一次完成。
    }
    TEST_CHECK(Result(id).state==CAN_TX_RESULT_COMPLETE && Result(id).completed_frames==6u);
    Init();
    id=Submit(3u,CAN_TX_PRIORITY_BACKGROUND,0u,50u);
    CANTxQueueProcess(&q,0u,Start,NULL,NULL,NULL);
    uint32_t urgent=Submit(1u,CAN_TX_PRIORITY_URGENT,1u,40u);
    CANTxQueueNotify(&q,0u,1u,0u);
    CANTxQueueProcess(&q,1u,Start,NULL,NULL,NULL);
    TEST_CHECK(Result(id).state==CAN_TX_RESULT_FAILED && Result(id).accepted_frames==1u);
    TEST_CHECK(Result(urgent).accepted_frames==1u && sent_id==0x501u);
    Init();
    id=Submit(2u,CAN_TX_PRIORITY_NORMAL,0xfffffff0u,10u);
    CANTxQueueProcess(&q,0xfffffff1u,Start,NULL,NULL,NULL);
    TEST_CHECK(CANTxQueueCancel(&q,id));
    TEST_CHECK(Result(id).pending_frames==1u && Result(id).state==CAN_TX_RESULT_CANCELLED);
    for (unsigned i=0u;i<100u;++i) {
        uint32_t n=Submit(1u,CAN_TX_PRIORITY_NORMAL,0u,50u);
        TEST_CHECK(CANTxQueueCancel(&q,n)); // 结果历史压力不能回收旧的在途结果。
    }
    TEST_CHECK(Result(id).pending_frames==1u);
    CANTxQueueNotify(&q,0u,1u,0u);
    TEST_CHECK(Result(id).state==CAN_TX_RESULT_CANCELLED && !Result(id).pending_frames);
    Init();
    id=Submit(1u,CAN_TX_PRIORITY_NORMAL,0xfffffff0u,10u);
    CANTxQueueProcess(&q,0xfffffff1u,Start,NULL,NULL,NULL);
    CANTxQueueProcess(&q,10u,Start,NULL,NULL,NULL);
    TEST_CHECK(Result(id).state==CAN_TX_RESULT_EXPIRED && Result(id).pending_frames==1u);
    CANTxQueueNotify(&q,0u,0u,55u);
    TEST_CHECK(Result(id).state==CAN_TX_RESULT_EXPIRED && Result(id).last_hal_error==55u);
    Init(); outcome=0;
    id=Submit(1u,CAN_TX_PRIORITY_NORMAL,0u,50u);
    for (unsigned i=0u;i<4u;++i) CANTxQueueProcess(&q,i,Start,NULL,NULL,NULL);
    TEST_CHECK(Result(id).state==CAN_TX_RESULT_FAILED && !Result(id).accepted_frames);
    Init(); slot=255u;
    id=Submit(1u,CAN_TX_PRIORITY_NORMAL,0u,50u);
    CANTxQueueProcess(&q,0u,Start,NULL,NULL,NULL);
    TEST_CHECK(q.ownership_uncertain && Result(id).pending_frames==1u);
    CANTxQueueProcess(&q,1u,Start,NULL,NULL,NULL);
    TEST_CHECK(calls==1u); // 已接受且无法关联的位置不能重发。
    Init();
    id=Submit(2u,CAN_TX_PRIORITY_NORMAL,0u,50u);
    CANTxQueueProcess(&q,0u,Start,NULL,NULL,NULL);
    CANTxQueueCancelAll(&q);
    TEST_CHECK(Result(id).state==CAN_TX_RESULT_CANCELLED && Result(id).pending_frames==1u);
    CANTxQueueNotify(&q,0u,0u,1u);
    TEST_CHECK(!Result(id).pending_frames && !Result(id).completed_frames);
    uint8_t byte=1u; CAN_TxFrame_t bad={0x800u,CAN_TX_ID_STANDARD,&byte,1u}; uint32_t untouched=123u;
    TEST_CHECK(CANTxQueueSubmit(&q,&q,&bad,1u,CAN_TX_PRIORITY_NORMAL,1u,20u,&untouched)==CAN_TX_SUBMIT_INVALID);
    TEST_CHECK(untouched==123u);
    Init();
    for (unsigned i=0u;i<16u;++i) (void)Submit(1u,CAN_TX_PRIORITY_NORMAL,0u,50u);
    bad.identifier=0x501u;
    TEST_CHECK(CANTxQueueSubmit(&q,&q,&bad,1u,CAN_TX_PRIORITY_NORMAL,0u,50u,&untouched)==CAN_TX_SUBMIT_FULL);
    TEST_CHECK(untouched==123u && q.scheduler.queued_count==16u); // 满组时不能部分写入或覆盖输出编号。
    return 0;
}
