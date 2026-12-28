/** @file replay.c
 * @brief 从 CAN、DR16 和惯性测量喂入真实控制代码，只替换 LED 与日志输出，不访问硬件。
 */
#include "board.h"
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

#define CHECK(v) do { if (!(v)) { \
    fprintf(stderr, "%s:%d: %s  t=%lu mode=%d stage=%d why=%d n=%u\n", \
            __FILE__, __LINE__, #v, (unsigned long)t, car.mode, car.cal.stage, car.stop, car.cal.next_wheel); \
    exit(1); } } while (0)
#define NEAR(a,b,tol) CHECK(fabsf((a)-(b)) < (tol))
#define D (0.0174532925199433f)
static Infantry car;
static uint32_t t;
static int face, sticks[5], ls, rs;
static unsigned mask, buses, led;
static bool allow, fresh_rc, fresh_imu, button;
static int enc[9], rpm[9], temp[9], dir[6];
static float pitch, w_yaw, w_pitch;
static uint8_t radio[18];
static char log_text[512];
volatile BoardStatus board_status;

void BoardLed(unsigned color) { led = color; }
void BoardLog(const char *s)
{
    CHECK(strlen(s) < sizeof log_text);
    strcpy(log_text, s);
}

// 发送端按位写 11 位数，无需与生产解包共享移位表达式。
static void PackRadio(void)
{
    memset(radio, 0, sizeof radio);
    for (int i = 0; i < 4; ++i) {
        unsigned raw = (unsigned)(1024 + sticks[i]);
        for (int j = 0; j < 11; ++j) {
            unsigned bit = (unsigned)(11*i + j);
            radio[bit/8] |= (uint8_t)(((raw >> j) & 1u) << (bit % 8));
        }
    }
    radio[5] |= (uint8_t)((ls << 6) | (rs << 4));
    unsigned dial = (unsigned)(1024 + sticks[4]);
    radio[16] = (uint8_t)dial;
    radio[17] = (uint8_t)(dial >> 8);
}

// 这份期望列表来自接线，不能由被测表 kPorts 生成。
static const unsigned feedback[] = {0x202,0x201,0x203,0x204,0x205,0x206,0x201,0x204,0x207};
static void Motor(unsigned i)
{
    unsigned e = (unsigned)enc[i] & 8191u;
    uint8_t d[8] = {(uint8_t)(e >> 8), (uint8_t)e, (uint8_t)((uint16_t)rpm[i] >> 8),
                    (uint8_t)rpm[i], 0xff, 0x9c, (uint8_t)temp[i], 0};
    CHECK(InfantryCan(&car, i <= 4 ? 1 : 2, feedback[i], d, sizeof d, t));
}
static void Reset(int top)
{
    CHECK(InfantryInit(&car));
    t = 0;
    mask = ALL_MOTORS_MASK;
    buses = 3;
    fresh_rc = fresh_imu = allow = true;
    button = false;
    face = top;
    ls = rs = RC_SW_DOWN;
    memset(sticks, 0, sizeof sticks);
    pitch = w_yaw = w_pitch = 0;
    for (unsigned i = 0; i < 9; ++i) {
        enc[i] = i == YAW ? 8110 : i == PITCH ? 70 : 500 * (int)i;
        rpm[i] = 0;
        temp[i] = i == LOADER ? 255 : 35;
        if (i < 6) dir[i] = i % 2 ? -1 : 1;
    }
}
static void Step(void)
{
    t += 2;
    for (unsigned j = 0; j < 9; ++j)
        if (mask & (1u << j)) Motor(j);
    if (fresh_rc && (!car.rc_valid || t - car.rc_ms >= 14)) {
        PackRadio();
        CHECK(InfantryDbus(&car, radio, sizeof radio, t));
    }
    if (fresh_imu) {
        float accel[3] = {0, sinf(pitch), face * cosf(pitch)};
        float gyro[3] = {face * w_pitch, sinf(pitch)*w_yaw, face*cosf(pitch)*w_yaw};
        InfantryImu(&car, accel, gyro, t);
    }
    InfantryStep(&car, t, buses, button, allow);
}
static void WaitMs(unsigned duration)
{
    for (unsigned ms = 0; ms < duration; ms += 2) Step();
}
// 给常规长测提供跟随中的反馈，堵转测试再单独把反馈固定为零。
static void FollowWheels(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        float demand = car.wheel_target[i] * dir[i] * 19.0f / (6.0f * D);
        rpm[i] += (int)lroundf((demand-rpm[i]) * 0.08f);
    }
}
static void MoveMs(unsigned duration)
{
    for (unsigned ms = 0; ms < duration; ms += 2) {
        FollowWheels();
        Step();
    }
}
static void Still(void)
{
    CanCommand out[3];
    CHECK(!InfantryFrames(&car,t,out));
    for (unsigned i = 0; i < 3; ++i)
        for (unsigned j = 0; j < 8; ++j) CHECK(out[i].data[j] == 0);
    for (unsigned i = 0; i < 6; ++i) CHECK(car.current[i] == 0);
}
static void Key(unsigned duration)
{
    button = true;
    WaitMs(duration);
    Still();
    button = false;
    WaitMs(20);
}
static void StartWheels(void)
{
    WaitMs(800);
    Key(1100);
    CHECK(car.cal.stage == LEARN_WHEELS);
}
static void HandWheel(unsigned i)
{
    rpm[i] = 620 * dir[i];
    for (int j = 0; j < 106; ++j) {
        enc[i] += 160 * dir[i];
        Step();
    }
    rpm[i] = 0;
    CHECK(car.cal.next_wheel == i+1 && car.cal.wheel_sign[i] == dir[i]);
    Still();
}
static void LearnBase(void)
{
    StartWheels();
    for (unsigned j = 0; j < 4; ++j) HandWheel(j);
    WaitMs(350);
    Key(120);
    CHECK(car.cal.stage == BASE_READY);
}

// 让编码器跨过 8191/0，生成与手动转动相符的陀螺和重力方向。
static void Pose(float yaw_deg, float pitch_deg)
{
    float initial_y = (enc[YAW]-8110) * dir[YAW] * (360.0f/8192);
    float initial_p = pitch / D;
    w_yaw = (yaw_deg - initial_y) * D;
    w_pitch = (pitch_deg - initial_p) * D;
    for (int k = 1; k <= 500; ++k) {
        float u = k/500.0f;
        pitch = (initial_p + u*(pitch_deg-initial_p))*D;
        enc[PITCH] = 70 + dir[PITCH]*(int)lroundf(pitch * (8192.0f/(360*D)));
        enc[YAW] = 8110 + dir[YAW]*(int)lroundf((initial_y + u*(yaw_deg-initial_y))*(8192.0f/360));
        Step();
    }
    w_pitch = w_yaw = 0;
    WaitMs(800);
}
static void LearnJoint(void)
{
    if (mask!=AXES_MASK) LearnBase();
    WaitMs(800);
    Key(120);
    CHECK(car.cal.stage == TAKE_LEFT_UP && car.cal.face == face);
    Pose(20, 12);
    Key(120);
    CHECK(car.cal.stage == TAKE_RIGHT_DOWN);
    Pose(-16, -9);
    Key(120);
    CHECK(car.cal.stage == TAKE_CENTER);
    Pose(0, 0);
    Key(120);
    CHECK(car.cal.stage == JOINT_READY);
    CHECK(car.cal.axis_sign[0] == dir[YAW] && car.cal.axis_sign[1] == dir[PITCH]);
    NEAR(car.cal.high[1], 12*D, 0.001f);
    NEAR(car.cal.low[0], -16*D, 0.001f);
}
static void Arm(bool joint)
{
    ls = rs = RC_SW_DOWN;
    WaitMs(1060);
    CHECK(car.ready);
    Still();
    ls = RC_SW_MID;
    rs = joint ? RC_SW_MID : RC_SW_DOWN;
    WaitMs(180);
    CHECK(car.mode == WAIT_NEUTRAL);
    Still();
    WaitMs(160);
    CHECK(car.mode == (joint ? RUN_JOINT : RUN_BASE));
    for (unsigned j = 0; j < 6; ++j) CHECK(car.current[j] == 0);
}
static int ReadI(const CanCommand *cmd, unsigned slot)
{
    return (int16_t)((uint16_t)cmd->data[slot*2] << 8 | cmd->data[slot*2+1]);
}
static void CheckFrames(bool joint)
{
    CanCommand out[3];
    CHECK(InfantryFrames(&car, t, out));
    CHECK(out[0].bus == 1 && out[0].id == 0x200);
    CHECK(out[1].bus == 1 && out[1].id == 0x1fe);
    CHECK(out[2].bus == 2 && out[2].id == 0x1fe);
    int index[] = {1,0,2,3};
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(ReadI(&out[0],i) == car.current[index[i]]);
        CHECK(ReadI(&out[1],i) == ((joint && i == 0) ? car.current[YAW] : 0));
        CHECK(ReadI(&out[2],i) == ((joint && i == 1) ? car.current[PITCH] : 0));
        CHECK(abs(car.current[i]) <= 1800);
    }
    CHECK(abs(car.current[YAW]) <= 2400 && abs(car.current[PITCH]) <= 2400);
}
static void Ports(void)
{
    Reset(1);
    Step();
    CHECK(car.fresh_mask == ALL_MOTORS_MASK);
    for (int i = 0; i < 9; ++i) {
        CHECK(car.motor[i].ecd == enc[i] && car.motor[i].effort == -100);
        CHECK(car.motor[i].temp_c == (i == LOADER ? 0 : 35));
    }
    uint8_t d[8] = {0};
    CHECK(!InfantryCan(&car, 1, 0x206, d, 8,t));
    CHECK(!InfantryCan(&car, 2, 0x205, d, 8,t));
    CHECK(!InfantryCan(&car, 2, 0x202, d, 8,t));
    CHECK(!InfantryCan(&car, 1, 0x207, d, 8,t));
    CHECK(!InfantryCan(&car, 1, 0x201, d, 7,t));
    CHECK(car.motor[FRICTION_L].valid && !car.motor[RF].valid);
    d[0] = 0x20;
    CHECK(!InfantryCan(&car, 1, 0x202, d, 8, t));
    CHECK(car.bad_can == 2);
    Still();
}
static void Radio(void)
{
    Reset(1);
    sticks[0] = -660; sticks[1]=660; sticks[2]=-500; sticks[3]=265; sticks[4]=-17;
    ls = 2; rs = 3; Step();
    CHECK(car.rc.rc.rocker_r_ == -660 && car.rc.rc.rocker_r1 == 660);
    CHECK(car.rc.rc.rocker_l_ == -500 && car.rc.rc.rocker_l1 == 265);
    CHECK(car.rc.rc.switch_left == 2 && car.rc.rc.switch_right == 3 && car.rc.rc.dial == -17);
    CHECK(!InfantryDbus(&car, radio, 17, t));
    CHECK(!InfantryDbus(&car, NULL, 18, t));
    sticks[1] = 661;
    PackRadio();
    CHECK(!InfantryDbus(&car, radio, 18, t));
    sticks[1] = 0; rs = 0; PackRadio();
    CHECK(!InfantryDbus(&car, radio, 18, t));
    CHECK(car.bad_rc == 4);
    Still();
}
static void Cal(void)
{
    Reset(1);
    allow = false;
    LearnJoint();
    ls = rs = RC_SW_DOWN;
    WaitMs(2300);
    sticks[3] = 400;
    WaitMs(250);
    Still();
    CHECK(car.mode == LOCKED);
    Reset(1);
    StartWheels();
    for (int i=0;i<28;++i) { enc[RF]+=150; Step(); }
    CHECK(car.cal.stage == NEED_WHEELS);
    Still();
}
static void Directions(void)
{
    for (unsigned variant=0;variant<16;++variant) {
        Reset(1);
        for (int i=0;i<4;++i) dir[i] = (variant & (1u<<i)) ? 1 : -1;
        LearnBase();
        Arm(false);
        sticks[1]=660;
        WaitMs(500);
        for (int i=0;i<4;++i) {
            CHECK(car.current[i]*dir[i] > 0);
            NEAR(car.wheel_target[i],0.35f/0.075f,0.0001f);
        }
        CheckFrames(false);
    }
}
static void Base(void)
{
    Reset(1);
    mask = 15; buses = 1; fresh_imu = false;
    LearnBase();
    Arm(false);
    sticks[0]=-660;
    MoveMs(600);
    const int left[4] = {-1,1,1,-1};
    for (int i=0;i<4;++i) NEAR(car.wheel_target[i],left[i]*0.35f/0.075f,0.001f);
    sticks[0] = 0; sticks[2]=-660;
    MoveMs(750);
    const int yaw[4] = {-1,1,-1,1};
    for (int i=0;i<4;++i) NEAR(car.wheel_target[i],yaw[i]*0.395f*0.55f/0.075f,0.001f);
    for (int i=0;i<4;++i) rpm[i]=dir[i]*950;
    WaitMs(20);
    CHECK(car.measured_valid);
    NEAR(car.measured.vx_m_s, 0.075f * 50 * 6 * D,0.0001f);
    NEAR(car.measured.vy_m_s,0,0.0001f);
    CheckFrames(false);
}
static void Joint(void)
{
    LearnJoint();
    mask = JOINT_MASK; // 摩擦轮和拨盘断开也允许人工联调。
    Arm(true);
    sticks[2]=-500; sticks[3]=430; sticks[1]=260;
    WaitMs(200);
    CHECK(car.current[YAW]*dir[YAW]>0 && car.current[PITCH]*dir[PITCH]>0);
    CHECK(car.current[0]*dir[0]>0 && car.current[1]*dir[1]>0);
    CheckFrames(true);
    pitch = 5*D;
    enc[PITCH]=70+dir[PITCH]*114;
    w_yaw = 0.2f; w_pitch = -0.1f;
    Step();
    NEAR(car.axis_rate[0], 0.2f, 0.0001f);
    NEAR(car.axis_rate[1], -0.1f, 0.0001f);
    CheckFrames(true);
}
static void Arming(void)
{
    Reset(1);
    ls=rs=1; WaitMs(2300); Still(); // 双上没有准备资格时绝不自旋。
    ls=rs=2; LearnBase();
    ls=rs=1; WaitMs(150); Still();
    ls=rs=2; WaitMs(970); Still(); CHECK(!car.ready);
    WaitMs(100); Still(); CHECK(car.ready);
    ls=3; rs=2; WaitMs(125); CHECK(car.mode==WAIT_NEUTRAL);
    sticks[2]=140; WaitMs(120);
    sticks[2]=0; WaitMs(1800);
    Still(); CHECK(!car.ready);
    Arm(false);
    ls=rs=2; WaitMs(16);
    Still();
    CHECK(car.mode==LOCKED);
    WaitMs(2100); Still();
}
static void Stop(void)
{
    Reset(1); LearnBase(); Arm(false);
    sticks[1]=220; WaitMs(60);
    CHECK(car.current[0]!=0);
    sticks[4]=401; WaitMs(16);
    CHECK(car.estop); Still();
    sticks[4]=sticks[1]=0; WaitMs(1400);
    CHECK(car.estop); Still();
    ls=rs=3; WaitMs(1100); CHECK(!car.estop); Still();
    Arm(false);
    button=true; Step(); Still();
    CHECK(car.stop==STOP_KEY);
}
static void Disconnect(void)
{
    Reset(1); LearnJoint(); Arm(true);
    fresh_rc=false; WaitMs(52); Still();
    CHECK(car.stop==STOP_RC);
    fresh_rc=true; WaitMs(1800); Still();
    Arm(true);
    mask &= ~(1u<<PITCH);
    WaitMs(22);
    CHECK(car.stop==STOP_FEEDBACK); Still();
    mask=ALL_MOTORS_MASK; WaitMs(1300); Still();
    Arm(true);
    fresh_imu=false; WaitMs(12);
    CHECK(car.stop==STOP_IMU); Still();
    fresh_imu=true; WaitMs(1500); Still();
    Arm(true);
    buses=1; Step(); Still();
    CHECK(car.stop==STOP_CAN);
}
static void Freshness(void)
{
    Reset(1); LearnBase(); Arm(false);
    sticks[1]=660; WaitMs(200);
    CanCommand out[3];
    CHECK(!InfantryFrames(&car,t+2,out));
    CHECK(!ReadI(&out[0],1));
    car.motor[LF].stamp_ms=t-19;
    CHECK(!InfantryFrames(&car,t+1,out));
    car.motor[LF].stamp_ms=t;
    car.rc_ms=t-49;
    CHECK(!InfantryFrames(&car,t+1,out));
    car.rc_ms=t;
    car.current[RB]=1801;
    CHECK(!InfantryFrames(&car,t,out) && !ReadI(&out[0],1));
}
static void Timing(void)
{
    Reset(1);
    t=UINT32_MAX-2200;
    LearnBase(); Arm(false); CheckFrames(false);
    t+=6; Step();
    CHECK(car.stop==STOP_TIME); Still();
    WaitMs(1200); Still();
}
static void Travel(void)
{
    Reset(1); LearnBase(); WaitMs(850); Key(120);
    Pose(-20, 12); Key(120); // 反向偏航不能通过左上采点。
    CHECK(car.cal.stage==TAKE_LEFT_UP && car.stop==STOP_CALIBRATION);
    Pose(20, 12); Key(120);
    CHECK(car.cal.stage==TAKE_RIGHT_DOWN);
    Pose(-18, -3); Key(120);
    CHECK(car.cal.stage==TAKE_RIGHT_DOWN && car.stop==STOP_CALIBRATION);
    Pose(-18, -8); Key(120);
    Pose(5, 0); Key(120); CHECK(car.cal.stage==TAKE_CENTER);
    Pose(0, 0); Key(120); CHECK(car.cal.stage==JOINT_READY);
    Still();
}
static void Corrupt(void)
{
    Reset(1); LearnBase(); Arm(false);
    CHECK(!InfantryDbus(&car,NULL,0,t)); CHECK(InfantryDbus(&car,radio,18,t));
    Step(); Still(); // 同一拍恢复的好帧不能覆盖一次失联。
    Arm(false);
    CHECK(!InfantryCan(&car,1,0x201,NULL,0,t));
    Step(); Still();
    Arm(false);
    temp[LB]=75; Step(); Still(); CHECK(car.stop==STOP_HOT);
    temp[LB]=35; Arm(false);
    rpm[RB]=2200; Step(); Still(); CHECK(car.stop==STOP_SPEED);
    rpm[RB]=0; Arm(false);
    car.wheel_pid[1].config.Kp=NAN;
    sticks[1]=300; WaitMs(30); Still();
}
static void Limits(void)
{
    Reset(1); LearnJoint(); Arm(true);
    enc[PITCH]=70+dir[PITCH]*260; Step();
    CHECK(car.stop==STOP_LIMIT); Still();
    enc[PITCH]=70; Arm(true);
    sticks[2]=-660; WaitMs(800);
    CHECK(car.stop==STOP_OUTPUT); Still(); // 惯性角长期不动，不能继续追目标。
}
static void Logs(void)
{
    Reset(1); Step(); Diagnostic(&car,202);
    CHECK(strstr(log_text,"RX=1FF") && strstr(log_text,"SW=22") && strstr(log_text,"MODE=LOCK"));
    CHECK(strstr(log_text,"IMU=0") && strstr(log_text,"RC=0") && led==RED);
    mask=JOINT_MASK; WaitMs(500); Diagnostic(&car,t);
    CHECK(strstr(log_text,"RX=03F") && strstr(log_text,"IMU=1") && strstr(log_text,"RC=1"));
    CHECK(strstr(log_text,"-,-,- RPM=") && strstr(log_text,"\r\n"));
}
static void Tracking(void)
{
    Reset(1); LearnBase(); Arm(false);
    sticks[1]=660;
    WaitMs(1050);
    CHECK(car.stop==STOP_TRACKING); Still();
    sticks[1]=0; Arm(false);
    sticks[1]=550; rpm[LF]=-200*dir[LF];
    WaitMs(400);
    CHECK(car.stop==STOP_TRACKING); Still();
    // 小陀螺的限速低于旧的堵转阈值。保持四轮零速，验证也能触发停机。
    Reset(1); LearnJoint(); WaitMs(1100); ls=rs=1;
    WaitMs(360); CHECK(car.mode==RUN_SPIN);
    WaitMs(900); CHECK(car.stop==STOP_TRACKING && !car.ready); Still();
}
static void Dial(void)
{
    Reset(-1); WaitMs(800);
    sticks[4]=-660; WaitMs(1080);
    sticks[4]=0; WaitMs(100);
    CHECK(car.cal.stage==LEARN_WHEELS && !car.estop);
    for (int i=0;i<4;++i) HandWheel(i);
    WaitMs(350);
    sticks[4]=-610; WaitMs(120);
    sticks[4]=0; WaitMs(40);
    CHECK(car.cal.stage==BASE_READY);
    Arm(false);
    sticks[4]=-610; WaitMs(20);
    CHECK(car.estop); Still();
}
static void Switchback(void)
{
    Reset(1); LearnJoint(); Arm(true);
    sticks[2]=250; WaitMs(80);
    CHECK(car.current[YAW]!=0);
    // 同一控制拍快速跨档，不能在旧档继续输出。
    ls=1; rs=1; PackRadio(); CHECK(InfantryDbus(&car,radio,18,t));
    ls=3; rs=3; PackRadio(); CHECK(InfantryDbus(&car,radio,18,t));
    Step(); Still();
    WaitMs(1400); Still();
    CHECK(car.mode==LOCKED);
}
static void Isolated(void)
{
    Reset(1); LearnBase(); Arm(false);
    sticks[1]=400;
    // 底盘档不依赖两轴和只读设备；坏的云台帧不得污染同号轮帧。
    CHECK(!InfantryCan(&car,2,0x206,NULL,0,t));
    mask=WHEELS_MASK; buses=1; fresh_imu=false; MoveMs(90);
    CheckFrames(false);
    CHECK(car.fresh_mask==WHEELS_MASK && car.mode==RUN_BASE);
    CHECK(!InfantryCan(&car,1,0x202,NULL,0,t));
    Step(); Still();
}
static void Stress(void)
{
    Reset(-1); LearnBase(); Arm(false);
    uint32_t rng=0x12345678u;
    for (int n=0;n<60000;++n) {
        if (n%7==0) {
            for (int j=0;j<4;++j) {
                rng = rng*1664525u+1013904223u;
                sticks[j]=(int)((rng>>8)%1321u)-660;
            }
        }
        FollowWheels(); Step(); CheckFrames(false);
        for (int i=0;i<4;++i) CHECK(fabsf(car.wheel_target[i])<=7.0001f);
    }
    ls=1; WaitMs(16); Still();
}

// 以下回放全部在进程内传字节，不打开串口。独立的逐位 CRC 可查出生产表或字节序错误。
static uint16_t BitCrc(const void *data, unsigned size)
{
    const uint8_t *p = data;
    uint16_t value = 0xffff;
    for (unsigned i = 0; i < size; ++i) {
        value ^= p[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            value = (value & 1u) ? (value >> 1) ^ 0x8408u : value >> 1;
    }
    return value;
}

static void Feed(const void *bytes, size_t n)
{
    InfantryVisionInput(&car, bytes, n, t, t);
}

static Vision_Recv_s Command(unsigned mode, float yaw, float pitch_sp)
{
    Vision_Recv_s f = {.head = {'S','P'}, .mode = (uint8_t)mode, .yaw = yaw, .pitch = pitch_sp};
    f.crc16 = BitCrc(&f, 27);
    return f;
}

static void Request(unsigned mode, float yaw, float pitch_sp)
{
    Vision_Recv_s f = Command(mode, yaw, pitch_sp);
    Feed(&f, sizeof f);
}

static Vision_Send_s Status(unsigned expected)
{
    Vision_Send_s s;
    CHECK(InfantryVisionStatus(&car,t,&s));
    CHECK(s.mode == expected && s.head[0]=='S' && s.head[1]=='P');
    CHECK(s.bullet_count==0 && s.bullet_speed==30.0f && BitCrc(&s,41)==s.crc16);
    float q2 = 0;
    for (int i=0; i<4; ++i) q2 += s.q[i]*s.q[i];
    NEAR(q2,1.0f,0.00001f);
    return s;
}

static void UsbReady(void)
{
    InfantryVisionLink(&car,true);
    Vision_Send_s s;
    CHECK(!InfantryVisionStatus(&car,t,&s));
    Request(0,0,0);
    Status(0);
}

static void ArmVision(void)
{
    Reset(1); LearnJoint(); UsbReady(); Arm(true);
    CHECK(car.vision.offer && !car.vision.tracking);
    Status(1);
}

static void AxisBench(void)
{
    Reset(1); mask=AXES_MASK; LearnJoint();
    CHECK(car.cal.axes_only && !car.cal.next_wheel);
    UsbReady(); WaitMs(1100); ls=2; rs=3; WaitMs(320);
    Request(1,0.02f,0); Step();
    CHECK(car.mode==RUN_GIMBAL && car.vision.tracking && car.current[YAW]!=0);
    // 四轮后来接入也不能自动补出轮向。未重新录入时连底盘档都不允许。
    mask=JOINT_MASK; WaitMs(60);
    ls=3; rs=2; WaitMs(310); Still(); CHECK(car.stop==STOP_CALIBRATION);
    ls=rs=2; LearnBase(); CHECK(!car.cal.axes_only); Arm(false); CheckFrames(false);
}

static void Modes(void)
{
    // 下=2，中=3，上=1。每档重新准备，避免前一档的输出掩盖本档缺少的控制。
    static const RunMode modes[3][3] = {
        {RUN_SPIN, RUN_SPIN, RUN_SPIN}, {LOCKED, LOCKED, RUN_GIMBAL}, {RUN_JOINT, RUN_BASE, RUN_JOINT}
    };
    for (int l=1;l<=3;++l) for (int r=1;r<=3;++r) {
        Reset(1); LearnJoint(); UsbReady();
        WaitMs(1100); CHECK(car.ready); Still();
        Request(1,0.1f,0); // 工作档位前的输入不得在切档后生效。
        ls=l; rs=r; WaitMs(310);
        RunMode expected = modes[l-1][r-1];
        CHECK(car.mode==expected && !car.vision.tracking);
        bool enabled = expected==RUN_JOINT || expected==RUN_GIMBAL || expected==RUN_SPIN;
        Status(enabled);
        // 测试输入即使含附加请求，也只能留下纯跟踪。三组白名单逐字核对。
        Request(2,0.04f,-0.03f); Step();
        CHECK(car.vision.tracking==enabled && car.vision.stripped==1);
        if (enabled) CHECK(car.vision.command.mode==1 && car.current[YAW]*dir[YAW]>0);
        if (expected==LOCKED) Still(); else CheckFrames(enabled);
        if (expected==RUN_SPIN) CHECK(car.wheel_target[LF]<0 && car.wheel_target[RF]>0);
        if (expected==RUN_GIMBAL) {
            mask=AXES_MASK; sticks[1]=540;
            WaitMs(80);
            CHECK(car.mode==RUN_GIMBAL && car.fresh_mask==AXES_MASK);
            CheckFrames(true);
            for (int i=0;i<4;++i) CHECK(car.current[i]==0 && !car.wheel_target[i]);
            mask=1u<<YAW; WaitMs(24); Still();
        }
    }
}

static void Observe(void)
{
    Reset(-1); allow=false; WaitMs(50); UsbReady();
    LearnJoint();
    WaitMs(1100); ls=rs=1; WaitMs(1500);
    Request(1,0.1f,0.01f); Step();
    CHECK(!car.vision.tracking && !car.ready && !car.vision.offer);
    Status(0); Still();
    InfantryImu(&car,NULL,NULL,t);
    Vision_Send_s s;
    CHECK(!InfantryVisionStatus(&car,t,&s));
}

static void SpStream(void)
{
    ArmVision();
    Vision_Recv_s f = Command(1,0.1f,-0.05f);
    uint8_t noise[] = {'X', 0, 'S'};
    for (unsigned n=1; n<sizeof f; ++n) {
        Feed(noise,sizeof noise); Feed(&f,n); Step();
        CHECK(!car.vision.tracking);
        uint32_t start=t-2;
        Feed((const uint8_t *)&f+n,sizeof f-n); Step();
        CHECK(car.vision.tracking && car.vision.first_ms==start);
        CHECK(car.current[YAW]*dir[YAW]>0 && car.current[PITCH]*dir[PITCH]>0);
        Request(0,0,0); Step();
        CHECK(!car.vision.tracking && car.current[YAW]==0 && car.current[PITCH]==0);
    }
    Vision_Recv_s two[] = {f,Command(0,0,0)};
    Feed(two,sizeof two); Step(); CHECK(!car.vision.tracking);
    two[0]=two[1]; two[1]=f;
    Feed(two,sizeof two); Step(); CHECK(car.vision.tracking);
    CHECK(car.vision.frames==61 && !car.vision.bad_crc);
}

static void SpReject(void)
{
    ArmVision();
    Request(1,0.04f,0.02f); Step(); CHECK(car.vision.tracking);
    Vision_Recv_s bad = Command(1,-0.03f,0);
    bad.crc16 ^= 0x100;
    Feed(&bad,sizeof bad); Step();
    CHECK(!car.vision.tracking && car.vision.bad_crc==1 && car.current[YAW]==0);
    for (int i=0;i<6;++i) {
        bad=Command(1,0,0);
        float x = i%2 ? INFINITY : NAN;
        memcpy((uint8_t *)&bad+3+4*i,&x,4);
        bad.crc16=BitCrc(&bad,27);
        Feed(&bad,sizeof bad); Step(); CHECK(!car.vision.tracking);
    }
    Request(3,0,0); Step(); CHECK(!car.vision.tracking);
    Request(1,3.2f,0); Step(); CHECK(!car.vision.tracking);
    Request(1,0,-10*D); Step(); CHECK(!car.vision.tracking); // 抬头超出 +9°。
    Request(1,0,7*D); Step(); CHECK(!car.vision.tracking);   // 低头超出 -6°。
    CHECK(car.vision.rejected==10 && car.mode==RUN_JOINT);
    Request(1,0,5*D); Step();
    CHECK(car.vision.tracking && car.current[PITCH]*dir[PITCH]<0);
}

static void SpAge(void)
{
    ArmVision();
    Vision_Recv_s f=Command(1,0.05f,-0.02f);
    Feed(&f,11); WaitMs(36); Feed((const uint8_t *)&f+11,18);
    WaitMs(12); CHECK(car.vision.tracking);
    Step(); CHECK(!car.vision.tracking && car.current[YAW]==0 && car.mode==RUN_JOINT);
    Feed(&f,18); WaitMs(58); Feed((const uint8_t *)&f+18,11); Step();
    CHECK(!car.vision.tracking);
    InfantryVisionInput(&car,(const uint8_t *)&f,sizeof f,t-51,t); Step();
    CHECK(!car.vision.tracking);
    // 毫秒回绕时，开门后的新帧仍有效，50 ms 处照样退回手动。
    Reset(1); t=UINT32_MAX-15000u; LearnJoint(); UsbReady(); Arm(true);
    CHECK(t>UINT32_MAX-5000u);
    while (t<UINT32_MAX-20u) Step();
    Request(1,0.05f,0); WaitMs(24);
    CHECK(t<20 && car.vision.tracking);
    WaitMs(26); CHECK(!car.vision.tracking);
}

static void Takeover(void)
{
    ArmVision();
    Request(1,0.10f,0); sticks[1]=480; WaitMs(30);
    CHECK(car.vision.tracking && car.wheel_target[LF]>0); // 右杆平移不打断跟踪。
    sticks[2]=600; WaitMs(16);
    CHECK(!car.vision.tracking && !car.vision.offer && car.current[YAW]*dir[YAW]<0);
    Status(0);
    Request(1,0.1f,0); sticks[2]=0; WaitMs(20);
    CHECK(car.vision.offer && !car.vision.tracking);
    Status(1);
    Request(1,0.1f,0); Step(); CHECK(car.vision.tracking && car.current[YAW]*dir[YAW]>0);
    Diagnostic(&car,t);
    CHECK(strstr(log_text,"SRC=SP") && strstr(log_text,"OFFER=1") && strstr(log_text,"MODE=FOLLOW"));
    // 即使下拍前已经收到左杆回中的新帧，短暂的手动接管也会使上次目标失效。
    sticks[2]=100; PackRadio(); CHECK(InfantryDbus(&car,radio,18,t));
    sticks[2]=0; PackRadio(); CHECK(InfantryDbus(&car,radio,18,t)); Step();
    CHECK(!car.vision.tracking && car.current[YAW]==0);
    Request(1,0.1f,0); Step(); fresh_rc=false; WaitMs(52);
    CHECK(car.stop==STOP_RC && !car.ready); Still(); Status(0);
    fresh_rc=true; WaitMs(1500); Still();
}

static void Reconnect(void)
{
    ArmVision();
    Vision_Recv_s f=Command(1,0.05f,0);
    Feed(&f,sizeof f); Step(); CHECK(car.vision.tracking);
    Feed(&f,10); InfantryVisionLink(&car,false); Step();
    CHECK(!car.vision.tracking && !car.vision.offer && car.current[YAW]==0);
    InfantryVisionLink(&car,true); Step();
    Feed((const uint8_t *)&f+10,19); Step();
    CHECK(!car.vision.tracking && !car.vision.handshake);
    // 标上次许可时刻的旧块即使刚交到前台也不接管。
    InfantryVisionInput(&car,(const uint8_t *)&f,sizeof f,car.vision.gate_ms,t); Step();
    CHECK(!car.vision.tracking);
    Request(1,0.05f,0); Step(); CHECK(car.vision.tracking);
    ls=rs=2; WaitMs(16); Still(); CHECK(!car.vision.tracking);
    ls=2;rs=3;WaitMs(300); CHECK(car.mode==RUN_GIMBAL && !car.vision.tracking);
}

static void Spin(void)
{
    Reset(-1); LearnJoint(); UsbReady(); WaitMs(1100);
    ls=rs=1; WaitMs(320); CHECK(car.mode==RUN_SPIN);
    // 模拟底盘匀速转过两圈，滑环使相机留在原朝向。陀螺读数为零，编码器绕回多次。
    for (int k=0;k<18000;++k) {
        enc[YAW]=8110-dir[YAW]*(int)lroundf(k*0.35f*0.002f*8192/(360*D));
        if (k%8==0) Request(1,0,0);
        FollowWheels(); Step();
        CHECK(car.mode==RUN_SPIN && car.vision.tracking && car.current[YAW]==0);
        NEAR(car.axis_actual[0],0,0.00001f);
        CheckFrames(true);
    }
    CHECK(fabsf(car.relative_yaw)<0.05f);
    NEAR(car.measured.wz_rad_s,0.35f,0.02f);
}

static void YawWrap(void)
{
    Reset(-1); LearnJoint(); UsbReady(); WaitMs(1060);
    // 人工转到靠近 +π 的位置，使能时不回零。-179° 只需向左再走约 2°。
    w_yaw=179*D/4; WaitMs(4000); w_yaw=0; enc[YAW]+=4073;
    ls=2; rs=3; WaitMs(320); CHECK(car.mode==RUN_GIMBAL);
    Vision_Send_s before=Status(1);
    NEAR(before.yaw,179*D,0.0003f);
    Request(1,-179*D,0); Step();
    CHECK(car.current[YAW]*dir[YAW]>0);
    w_yaw=0.4f;
    for (int i=0;i<40;++i) {
        if (i%10==0) Request(1,-179*D,0);
        Step();
    }
    Vision_Send_s after=Status(1);
    CHECK(after.yaw < -3.1f && before.q[3]*after.q[3]>0.999f);
    CHECK(car.mode==RUN_GIMBAL && car.vision.tracking);
}

static void Coupled(void)
{
    ArmVision();
    // 云台在车身左侧 90°。前推右杆应变成车身左移，底盘同时向左跟随。
    enc[YAW]=8110+dir[YAW]*2048; sticks[1]=660;
    MoveMs(1000);
    CHECK(car.mode==RUN_JOINT && !car.vision.tracking);
    NEAR(car.measured.vx_m_s,0,0.01f);
    CHECK(car.measured.vy_m_s>0.29f && car.measured.wz_rad_s>0.44f);
    NEAR(car.axis_actual[0],0,0.0001f);
    // 俯仰上抬时 SP 为负，四元数和角速度必须同步翻转。
    pitch=5*D; enc[PITCH]=70+dir[PITCH]*114; w_pitch=0.2f; Step();
    Vision_Send_s s=Status(1);
    NEAR(s.pitch,-5*D,0.001f); NEAR(s.pitch_vel,-0.2f,0.0001f);
    NEAR(s.q[1],-sinf(2.5f*D),0.0005f);
}

// 人造转动模型只用来暴露符号、坐标系、跨圈和跟踪中断问题，系数不是实车参数。
// 输入为真实控制器算出的有符号指令，下一拍再把模型的传感器读数交还固件。
static void MovingView(void)
{
    Reset(-1); dir[YAW]=-1; dir[PITCH]=1; LearnJoint(); UsbReady();
    WaitMs(1100); ls=rs=1; WaitMs(310); CHECK(car.mode==RUN_SPIN);
    float world=0, body=0, largest_y=0, largest_p=0;
    const float dt=0.002f;
    for (int i=0; i<18000; ++i) {
        float seconds=i*dt;
        float target_y=remainderf(0.19f*seconds,360*D);
        float target_p=0.049f*sinf(1.6f*seconds);
        if (i%5==0) Request(1,target_y,-target_p); // 100 Hz 绝对角，传感器与控制 500 Hz。
        w_yaw += dt*(car.current[YAW]*dir[YAW]*0.012f - 0.5f*w_yaw);
        w_pitch += dt*(car.current[PITCH]*dir[PITCH]*0.010f - 0.5f*w_pitch);
        world += w_yaw*dt;
        pitch += w_pitch*dt;
        body += 0.35f*dt;
        enc[YAW]=8110+dir[YAW]*(int)lroundf((world-body)*8192/(360*D));
        enc[PITCH]=70+dir[PITCH]*(int)lroundf(pitch*8192/(360*D));
        FollowWheels(); Step();
        CHECK(car.mode==RUN_SPIN && car.vision.tracking);
        CheckFrames(true);
        largest_y=fmaxf(largest_y,fabsf(remainderf(world-target_y,360*D)));
        largest_p=fmaxf(largest_p,fabsf(pitch-target_p));
    }
    CHECK(world>360*D && body>720*D && largest_y<4*D && largest_p<2*D);
    printf("synthetic only: 36 s spin, 3600 SP samples, max angular errors rad %.5f %.5f\n",
           (double)largest_y,(double)largest_p);
    InfantryVisionLink(&car,false);
    Step();
    CHECK(!car.vision.tracking && car.mode==RUN_SPIN);
    NEAR(car.axis_target[0],car.axis_actual[0],0.00001f);
    NEAR(car.axis_target[1],car.axis_actual[1],0.00001f);
}

int main(int argc,char **argv)
{
    static const char *const names[] = {"ports","dr16","calibration","direction","base","joint","flipped","arm",
                                       "stop","disconnect","freshness","timing","travel","corruption","limits","diagnostics",
                                       "stress","tracking","dial","switchback","isolated",
                                       "modes","observe","spstream","spreject","spage","takeover","reconnect",
                                       "spin","yawwrap","coupled","axisbench","moving"};
    bool ran=false;
    for (unsigned i=0;i<sizeof names/sizeof names[0];++i) {
        if (argc>1 && strcmp(names[i],argv[1])) continue;
        ran=true;
        switch (i) {
        case 0: Ports(); break;
        case 1: Radio(); break;
        case 2: Cal(); break;
        case 3: Directions(); break;
        case 4: Base(); break;
        case 5: Reset(1); Joint(); break;
        case 6: Reset(-1); dir[YAW]=-1; dir[PITCH]=1; Joint(); break;
        case 7: Arming(); break;
        case 8: Stop(); break;
        case 9: Disconnect(); break;
        case 10: Freshness(); break;
        case 11: Timing(); break;
        case 12: Travel(); break;
        case 13: Corrupt(); break;
        case 14: Limits(); break;
        case 15: Logs(); break;
        case 16: Stress(); break;
        case 17: Tracking(); break;
        case 18: Dial(); break;
        case 19: Switchback(); break;
        case 20: Isolated(); break;
        case 21: Modes(); break;
        case 22: Observe(); break;
        case 23: SpStream(); break;
        case 24: SpReject(); break;
        case 25: SpAge(); break;
        case 26: Takeover(); break;
        case 27: Reconnect(); break;
        case 28: Spin(); break;
        case 29: YawWrap(); break;
        case 30: Coupled(); break;
        case 31: AxisBench(); break;
        case 32: MovingView(); break;
        }
        printf("PASS %s\n",names[i]);
    }
    return ran ? 0 : 2;
}
