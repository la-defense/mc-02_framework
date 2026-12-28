/** @file usb_peer.c
 * @brief 内存中的 USB 主机。替代 DWC2 硬件接口，用真实 TinyUSB 控制传输和 CDC FIFO。
 */
#include "usb_peer.h"
#include "board.h"
#include "crc.h"
#include "tusb.h"
#include "device/dcd.h"
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

#define VERIFY(expr) do { if (!(expr)) { \
    fprintf(stderr,"USB replay: %s:%d %s ms=%u mode=%u stop=%u\n", \
            __FILE__, __LINE__, #expr, now, car.mode, car.stop); exit(1); } } while(0)

static Infantry car;
static uint32_t now;
static bool gimbal;
volatile BoardStatus board_status;
uint32_t Millis(void) { return now; }
void BoardUsbPins(void) {}
uint8_t BoardUid(unsigned i) { return (uint8_t)i; }

// 每个端点只有一次未完成的传输。控制面使用线性内存，CDC 和 F407 从同种 FIFO 收发。
typedef struct {
    uint8_t *buffer;
    tu_fifo_t *fifo;
    unsigned len;
    bool queued;
} Transfer;
static Transfer ep[256];
static unsigned opened;

bool dcd_init(uint8_t port, const tusb_rhport_init_t *p)
{
    return !port && p->role == TUSB_ROLE_DEVICE && p->speed == TUSB_SPEED_FULL;
}
void dcd_int_handler(uint8_t port) { (void)port; }
void dcd_int_enable(uint8_t port) { (void)port; }
void dcd_int_disable(uint8_t port) { (void)port; }
void dcd_sof_enable(uint8_t port, bool on) { (void)port; (void)on; }
void dcd_remote_wakeup(uint8_t port) { (void)port; }
void dcd_connect(uint8_t port) { (void)port; }
void dcd_disconnect(uint8_t port) { (void)port; }
void dcd_edpt_stall(uint8_t port, uint8_t a) { (void)port; (void)a; VERIFY(false); }
void dcd_edpt_clear_stall(uint8_t port, uint8_t a) { (void)port; (void)a; }
void dcd_edpt_close_all(uint8_t port) { (void)port; opened = 0; }
// CDC 不使用等时端点。保留拒绝路径，不把没实现的硬件能力虚报成成功。
bool dcd_edpt_iso_alloc(uint8_t port, uint8_t a, uint16_t n)
{
    (void)port; (void)a; (void)n;
    return false;
}
bool dcd_edpt_iso_activate(uint8_t port, const tusb_desc_endpoint_t *ep_desc)
{
    (void)port; (void)ep_desc;
    return false;
}

bool dcd_edpt_open(uint8_t port, const tusb_desc_endpoint_t *d)
{
    VERIFY(!port);
    unsigned a = d->bEndpointAddress;
    if (a==0x81 && d->wMaxPacketSize==8) opened |= 1;
    else if (a==0x02 && d->wMaxPacketSize==64) opened |= 2;
    else if (a==0x82 && d->wMaxPacketSize==64) opened |= 4;
    else VERIFY(false);
    return true;
}

bool dcd_edpt_xfer(uint8_t port, uint8_t a, uint8_t *buf, uint16_t n, bool isr)
{
    (void)isr;
    VERIFY(!port && !ep[a].queued && !(a&0x7f));
    ep[a] = (Transfer){buf, NULL, n, true};
    return true;
}
bool dcd_edpt_xfer_fifo(uint8_t port, uint8_t a, tu_fifo_t *fifo, uint16_t n, bool isr)
{
    (void)isr;
    VERIFY(!port && !ep[a].queued && (a==2 || a==0x82));
    ep[a] = (Transfer){NULL, fifo, n, true};
    return true;
}
void dcd_set_address(uint8_t port, uint8_t addr)
{
    VERIFY(addr==5);
    VERIFY(dcd_edpt_xfer(port,0x80,NULL,0,false));
}

static void Finish(unsigned a, unsigned size)
{
    VERIFY(ep[a].queued && size<=ep[a].len);
    ep[a].queued=false;
    dcd_event_xfer_complete(0,(uint8_t)a,size,XFER_RESULT_SUCCESS,true);
    UsbPoll(&car);
}

static void Setup(uint8_t type, uint8_t request, uint16_t value, uint16_t length)
{
    tusb_control_request_t req = {.bmRequestType=type, .bRequest=request,
                                  .wValue=value, .wIndex=0, .wLength=length};
    dcd_event_setup_received(0,(const uint8_t *)&req,true);
    UsbPoll(&car);
}

static void Enumerate(void)
{
    memset(ep,0,sizeof ep);
    opened=0;
    dcd_event_bus_reset(0,TUSB_SPEED_FULL,true);
    UsbPoll(&car);
    Setup(0x80,TUSB_REQ_GET_DESCRIPTOR,TUSB_DESC_DEVICE<<8,18);
    VERIFY(ep[0x80].len==18 && ep[0x80].buffer[1]==TUSB_DESC_DEVICE);
    Finish(0x80,18);
    Finish(0,0);
    Setup(0,TUSB_REQ_SET_ADDRESS,5,0);
    Finish(0x80,0);
    Setup(0x80,TUSB_REQ_GET_DESCRIPTOR,(TUSB_DESC_STRING<<8)|3,64);
    VERIFY(ep[0x80].len==50 && ep[0x80].buffer[1]==TUSB_DESC_STRING);
    Finish(0x80,50);
    Finish(0,0);
    Setup(0,TUSB_REQ_SET_CONFIGURATION,1,0);
    Finish(0x80,0);
    VERIFY(opened==7 && tud_cdc_ready() && !tud_cdc_connected() && ep[2].queued);
    // 模拟主机设置 921600、8N1，但不置 DTR；端点仍要可用。
    Setup(0x21,CDC_REQUEST_SET_LINE_CODING,0,7);
    uint8_t coding[7]={0,0x10,0x0e,0,0,0,8};
    VERIFY(ep[0].len==7);
    memcpy(ep[0].buffer,coding,7);
    Finish(0,7);
    Finish(0x80,0);
    cdc_line_coding_t readback;
    tud_cdc_get_line_coding(&readback);
    VERIFY(readback.bit_rate==921600 && car.vision.online);
}

// 时间只随测试输入推进。生成已知安装下的重力、两根轴反馈和 DT7 中立杆。
void PeerAdvance(unsigned ms)
{
    for (unsigned i=0;i<ms;++i) {
        ++now;
        if (!(now%2)) {
            if (!(now%10)) {
                uint8_t rc[18]={0,4,32,0,1,0xa8};
                rc[5] = gimbal ? 0xb8 : 0xa8; // 左下右中或双下。
                rc[17]=4;
                VERIFY(InfantryDbus(&car,rc,18,now));
            }
            uint8_t data[8]={0x10,0,0,0,0,0,30,0};
            VERIFY(InfantryCan(&car,1,0x205,data,8,now));
            data[1]=86;
            VERIFY(InfantryCan(&car,2,0x206,data,8,now));
            float up=86.0f*6.283185307f/8192.0f;
            float a[3]={0,sinf(up),cosf(up)};
            float w=now<=1000 ? 0.3f : 0; // 第一秒产生约 +0.30 rad 的偏航，再保持静止。
            float gyro[3]={0,w*a[1],w*a[2]};
            InfantryImu(&car,a,gyro,now);
            InfantryStep(&car,now,BUSES_OK,false,true);
        }
        UsbPoll(&car);
    }
}

void PeerBegin(void)
{
    VERIFY(InfantryInit(&car));
    // 此用例单测 USB，标定输入由 replay.c 的四次人工采点用例另行覆盖。
    car.cal=(MountCalibration){.stage=JOINT_READY,.face=1,.center={4096,4096},
        .axis_sign={1,1},.low={-0.32f,-0.20f},.high={0.32f,0.20f}};
    VERIFY(UsbInit());
    Enumerate();
    PeerAdvance(1100);
    VERIFY(car.ready && car.mode==LOCKED && !car.vision.handshake);
}

void PeerGimbal(int enabled) { gimbal=enabled!=0; }
void PeerDtr(int enabled)
{
    Setup(0x21,CDC_REQUEST_SET_CONTROL_LINE_STATE,enabled ? 1 : 0,0);
    Finish(0x80,0);
}
int PeerTracking(void) { return car.vision.tracking && car.mode==RUN_GIMBAL; }

void PeerSend(const uint8_t *p, size_t size)
{
    VERIFY(ep[2].queued && size>0 && size<=64 && size<=ep[2].len);
    VERIFY(tu_fifo_write_n(ep[2].fifo,p,(uint16_t)size)==size);
    Finish(2,(unsigned)size);
}

size_t PeerStatus(uint8_t *out)
{
    if (!ep[0x82].queued) return 0;
    VERIFY(ep[0x82].len==43);
    VERIFY(tu_fifo_read_n(ep[0x82].fifo,out,43)==43);
    Finish(0x82,43);
    VERIFY(VisionProtocolCheckCRC16(out,43));
    return 43;
}

static void Offer(uint8_t mode)
{
    Vision_Recv_s f={.head={'S','P'},.mode=mode,.yaw=0.34f,.pitch=-0.09f};
    uint32_t crc;
    VERIFY(CRCCompute(CRC16_SP_REFEREE,(const uint8_t *)&f,27,&crc)==CRC_OK);
    f.crc16=(uint16_t)crc;
    PeerSend((const uint8_t *)&f,3);
    PeerAdvance(1);
    PeerSend((const uint8_t *)&f+3,26);
}

void PeerTest(void)
{
    PeerBegin();
    uint8_t s[43];
    VERIFY(!PeerStatus(s));
    Offer(0); PeerAdvance(2);
    VERIFY(PeerStatus(s)==43 && s[2]==0);
    PeerGimbal(1);
    unsigned statuses=0;
    for (int i=0;i<320;++i) {
        PeerAdvance(1);
        if (PeerStatus(s)) ++statuses;
    }
    VERIFY(statuses==64 && s[2]==1 && car.vision.offer);
    Offer(1); PeerAdvance(3);
    VERIFY(PeerTracking() && car.current[YAW]>0 && car.current[PITCH]>0);
    // PC 停止读取而仍在发命令：不能靠单方向的通信保持跟踪。
    for (int i=0;i<6;++i) { Offer(1); PeerAdvance(7); }
    VERIFY(!PeerTracking() && !car.vision.online && board_status.usb_drop==1);
    VERIFY(PeerStatus(s)==43);
    PeerAdvance(5);
    VERIFY(!PeerStatus(s) && !car.vision.handshake);
    Offer(0); PeerAdvance(3); VERIFY(PeerStatus(s)==43);
    Offer(1); PeerAdvance(2); VERIFY(PeerTracking());
    dcd_event_bus_signal(0,DCD_EVENT_SUSPEND,true);
    VERIFY(!UsbSessionCurrent());
    PeerAdvance(3); VERIFY(!PeerTracking());
    dcd_event_bus_signal(0,DCD_EVENT_RESUME,true);
    PeerAdvance(3); VERIFY(!car.vision.handshake);
    Enumerate();
    PeerAdvance(5); VERIFY(!PeerStatus(s));
    Offer(0); PeerAdvance(4);
    VERIFY(PeerStatus(s)==43 && s[2]==1);
    PeerDtr(1);
    Offer(1); PeerAdvance(3); VERIFY(PeerTracking());
    PeerDtr(0);
    PeerAdvance(3); VERIFY(!PeerTracking());
    Enumerate(); PeerAdvance(6); VERIFY(!PeerStatus(s));
    PeerDtr(1); PeerAdvance(8);
    VERIFY(PeerStatus(s)==43 && s[2]==1 && !PeerTracking() && !car.vision.handshake);
    printf("PASS CDC FS: EP0 + 921600, no DTR, %u statuses/320ms, TX stall, suspend, reset, DTR close\n",
           statuses);
}
