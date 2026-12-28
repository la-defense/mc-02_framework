/** @file diagnostic.c
 * @brief 外壳 UART2 的 TX 口输出 115200 8N1 文本，LED 提示当前人工操作，不接收配置命令。
 */
#include "board.h"
#include <string.h>

typedef struct { char s[511]; unsigned n; } Line;

static void Put(Line *line, char ch)
{
    if (line->n + 1 < sizeof line->s) line->s[line->n++] = ch;
}
static void Text(Line *line, const char *text)
{
    while (*text) Put(line, *text++);
}
static void Integer(Line *line, int32_t value)
{
    uint32_t number = (uint32_t)value;
    if (value < 0) {
        Put(line, '-');
        number = 0u - number; // 最小负数也先按无符号取反，避免溢出。
    }
    char digits[10];
    unsigned n = 0;
    do {
        digits[n++] = (char)('0' + number % 10u);
        number /= 10u;
    } while (number);
    while (n) Put(line, digits[--n]);
}
static void Mask(Line *line, uint16_t mask)
{
    const char *hex = "0123456789ABCDEF";
    for (int i = 8; i >= 0; i -= 4) Put(line, hex[(mask >> i) & 15]);
}

// 一轮 2 秒，短闪次数表示下一步的轮位或云台姿态。
static unsigned Blink(uint32_t ms, unsigned color, unsigned count)
{
    uint32_t part = ms % 2000u;
    return part < 320u * count && part % 320u < 160u ? color : LED_OFF;
}

static unsigned Indication(const Infantry *c, uint32_t ms)
{
    if (c->estop || !c->rc_valid || ms - c->rc_ms >= RC_LIMIT_MS) return RED;
    if (c->mode == RUN_BASE) return GREEN;
    if (UsesAxes(c->mode)) return c->vision.tracking ? WHITE : CYAN;
    if (c->mode == WAIT_NEUTRAL) return Blink(ms, GREEN, 2);
    if (c->stop != STOP_NONE && c->stop != STOP_SWITCH) return Blink(ms, RED, 2);
    switch (c->cal.stage) {
    case NEED_WHEELS: return AMBER;
    case LEARN_WHEELS: return c->cal.next_wheel < 4 ? Blink(ms, AMBER, 1u + c->cal.next_wheel) : WHITE;
    case BASE_READY: return BLUE;
    case TAKE_LEFT_UP: return Blink(ms, PURPLE, 1);
    case TAKE_RIGHT_DOWN: return Blink(ms, PURPLE, 2);
    case TAKE_CENTER: return Blink(ms, PURPLE, 3);
    case JOINT_READY: return PURPLE;
    default: return RED;
    }
}

void Diagnostic(const Infantry *c, uint32_t ms)
{
    static uint32_t last;
    BoardLed(Indication(c, ms));
    if (ms - last < 200u) return;
    last = ms;
    static const char *const stage[] = {"START","WHEELS","BASE_OK","LEFT_UP","RIGHT_DOWN","CENTER","JOINT_OK"};
    static const char *const mode[] = {"LOCK","HOLD","BASE","FOLLOW","GIMBAL","SPIN"};
    static const char *const why[] = {"OK","RC","SW","ESTOP","CAN","RX","IMU","TIME",
                                    "LIMIT","MATH","KEY","SPEED","CAL","NEUTRAL","OUTPUT","TEMP","TRACK"};
    Line line = {0};
    Text(&line, ENABLE_JOINT ? "VISION " : "OBS ");
    Integer(&line, (int32_t)(ms & INT32_MAX));
    Text(&line, " MODE="); Text(&line, mode[c->mode]);
    Text(&line, " WHY="); Text(&line, why[c->stop]);
    Text(&line, " CAL="); Text(&line, stage[c->cal.stage]);
    Text(&line, " N="); Integer(&line, c->cal.next_wheel);
    Text(&line, " READY="); Integer(&line, c->ready);
    Text(&line, " BUS="); Integer(&line, board_status.buses);
    Text(&line, " RX="); Mask(&line, c->fresh_mask);
    Text(&line, " SW="); Integer(&line, c->rc.rc.switch_left); Integer(&line, c->rc.rc.switch_right);
    Text(&line, " STICK="); Integer(&line, c->rc.rc.rocker_l_);
    Put(&line, ','); Integer(&line, c->rc.rc.rocker_l1);
    Put(&line, ','); Integer(&line, c->rc.rc.rocker_r_);
    Put(&line, ','); Integer(&line, c->rc.rc.rocker_r1);
    Text(&line, " D="); Integer(&line, c->rc.rc.dial);
    Text(&line, " RC="); Integer(&line, c->rc_valid && ms - c->rc_ms < RC_LIMIT_MS);
    Text(&line, " IMU="); Integer(&line, c->imu.valid && ms - c->imu.stamp_ms < IMU_LIMIT_MS);
    Text(&line, " USB="); Integer(&line, c->vision.online);
    Text(&line, " UTX="); Integer(&line, (int32_t)board_status.usb_tx);
    Text(&line, " UDROP="); Integer(&line, (int32_t)board_status.usb_drop);
    Text(&line, " SP="); Integer(&line, (int32_t)c->vision.frames);
    Text(&line, " M2="); Integer(&line, (int32_t)c->vision.stripped);
    Text(&line, " CRC="); Integer(&line, (int32_t)c->vision.bad_crc);
    Text(&line, " BAD="); Integer(&line, (int32_t)c->vision.rejected);
    Text(&line, " AGE="); Integer(&line, c->vision.pending ? (int32_t)(ms-c->vision.first_ms) : -1);
    Text(&line, " OFFER="); Integer(&line, c->vision.offer);
    Text(&line, " SRC="); Text(&line, c->vision.tracking ? "SP" : UsesAxes(c->mode) ? "RC" : "-");
    Text(&line, " ANG10="); // 世界偏航、相对偏航、物理俯仰，单位 0.1°，只在使能后使用。
    Integer(&line, (int32_t)(572.9578f * c->axis_actual[0])); Put(&line, ',');
    Integer(&line, (int32_t)(572.9578f * c->relative_yaw)); Put(&line, ',');
    Integer(&line, (int32_t)(572.9578f * c->axis_actual[1]));
    Text(&line, " MG=");
    for (unsigned j = 0; j < 3; ++j) {
        if (j) Put(&line, ',');
        Integer(&line, (int32_t)(c->imu.mean_accel[j] * 1000.0f));
    }
    Text(&line, " SIGN=");
    for (unsigned i = 0; i < 6; ++i) {
        int sign = i < 4 ? c->cal.wheel_sign[i] : c->cal.axis_sign[i-4];
        Put(&line, sign > 0 ? '+' : sign < 0 ? '-' : '?');
    }
    Text(&line, " FACE="); Integer(&line, c->cal.face);
    Text(&line, " ZERO="); Integer(&line, c->cal.center[0]); Put(&line, ','); Integer(&line, c->cal.center[1]);
    Text(&line, " RANGE10="); // 只在 JOINT_OK 后读取，顺序为右、左、下、上，单位 0.1°。
    for (unsigned j = 0; j < AXES; ++j) {
        if (j) Put(&line, ',');
        Integer(&line, (int32_t)(572.9578f * c->cal.low[j]));
        Put(&line, ',');
        Integer(&line, (int32_t)(572.9578f * c->cal.high[j]));
    }
    Text(&line, " ECD=");
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (i) Put(&line, ',');
        if (c->fresh_mask & (1u << i)) Integer(&line, c->motor[i].ecd);
        else Put(&line, '-');
    }
    Text(&line, " RPM=");
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (i) Put(&line, ',');
        if (c->fresh_mask & (1u << i)) Integer(&line, c->motor[i].rpm);
        else Put(&line, '-');
    }
    Text(&line, " I=");
    for (unsigned i = 0; i < 6; ++i) {
        if (i) Put(&line, ',');
        Integer(&line, c->current[i]);
    }
    Text(&line, " DROP="); Integer(&line, (int32_t)board_status.rx_drops);
    Text(&line, " TXERR="); Integer(&line, (int32_t)board_status.tx_faults);
    Text(&line, " LATE="); Integer(&line, (int32_t)board_status.late);
    if (line.n > sizeof line.s - 3) {
        // 计数器全部很长时保持行边界；末尾 * 表示本行有字段未显示。
        line.n = sizeof line.s - 4;
        Put(&line, '*');
    }
    Text(&line, "\r\n");
    BoardLog(line.s);
}
