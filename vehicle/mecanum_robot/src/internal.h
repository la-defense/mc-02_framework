/** @file internal.h
 * @brief C 板产品内部共用的计时、方向和校准接口。调用前先完成 InfantryInit。
 */
#ifndef DJI_C_INTERNAL_H
#define DJI_C_INTERNAL_H
#include "infantry.h"
#include "std_cmd.h"
#include "vector3.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define RAD(deg) ((deg) * 0.0174532925199433f)
#define GEAR 19.0f
#define RPM_TO_WHEEL (RAD(6.0f) / GEAR)
#define ENCODER_RAD (RAD(360.0f) / 8192.0f)
#define WHEEL_MAX 1800
#define GIMBAL_MAX 2400
#define STICK_DEAD 35
#define ESTOP_DIAL 300

// 只在小于半圈的手动行程或相邻采样间使用，跨零时保留正确符号。
static inline int EncoderDelta(uint16_t next, uint16_t last)
{
    int d = (int)next - (int)last;
    if (d > 4095) d -= 8192;
    if (d < -4096) d += 8192;
    return d;
}

static inline float Clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

static inline bool Running(const Infantry *c)
{
    return RequiredMotors(c->mode) != 0;
}

// 输入是两个单圈角之差或一次小步积分；常数时间回绕，不能对异常值循环减圈。
static inline float Shortest(float a)
{
    if (a > RAD(180.0f)) a -= RAD(360.0f);
    if (a < -RAD(180.0f)) a += RAD(360.0f);
    return a;
}

static inline float PitchLow(const Infantry *c) { return fmaxf(-RAD(12.0f), c->cal.low[1] + RAD(3.0f)); }
static inline float PitchHigh(const Infantry *c) { return fminf(RAD(12.0f), c->cal.high[1] - RAD(3.0f)); }

// 只累加连续时间；任何一次不满足都重新起算。
static inline bool Held(HoldTime *hold, bool condition, uint32_t ms, unsigned duration)
{
    if (!condition) {
        hold->active = 0;
        return false;
    }
    if (!hold->active) {
        hold->since = ms;
        hold->active = 1;
    }
    return (uint32_t)(ms - hold->since) >= duration;
}

static inline bool RadioFresh(const Infantry *c, uint32_t ms)
{
    return c->rc_valid && ms - c->rc_ms < RC_LIMIT_MS;
}

static inline bool ImuFresh(const Infantry *c, uint32_t ms)
{
    return c->imu.valid && ms - c->imu.stamp_ms < IMU_LIMIT_MS;
}

uint16_t FreshMotors(const Infantry *c, uint32_t ms);
bool Centered(const RC_ctrl_t *r);
void LearnWheel(Infantry *c, unsigned wheel, int delta);
void CalibrationStep(Infantry *c, uint32_t ms, bool key, bool safe, unsigned buses, float dt);
bool ReadAxes(Infantry *c);
void ChangeMode(Infantry *c);
void VisionGate(Infantry *c, bool offer, uint32_t ms);
bool VisionTarget(Infantry *c, uint32_t ms, float goal[AXES]);
void ClearControl(Infantry *c);
bool RunControl(Infantry *c, uint32_t ms, float dt);
#endif
