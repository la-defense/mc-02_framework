/** @file gimbal_smc.c
 * @brief 线性滑模面与饱和趋近项；可用同帧导数或按实际间隔估计，限制启动和换向输出。
 * @note 参考SMC/FTSMC公开方程，出处与取舍见学习笔记33；不采用固定采样间隔或符号跳变。
 */
#include "gimbal_smc.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
static float Bound(float x, float limit) {return fminf(fmaxf(x, -limit), limit);}
uint8_t GimbalSmcConfigValid(const GimbalSmcConfig_t *c)
{
    if (c == NULL) return 0u;
    const float v[] = {c->lambda,c->reach_gain,c->switch_accel,c->boundary_rate,c->drive_gain,
        c->angle_deadband_rad,c->target_rate_max,c->target_accel_max,c->rate_filter_s,
        c->output_slew_raw_s,c->output_max};
    for (unsigned i=0u;i<sizeof(v)/sizeof(v[0]);++i)
        if (!isfinite(v[i]) || v[i] <= 0.0f) return 0u;
    return c->max_dt_ms > 0u && c->max_dt_ms <= 50u && c->sampled_target <= 1u;
}
void GimbalSmcReset(GimbalSmcState_t *s) {if (s != NULL) memset(s,0,sizeof(*s));}
uint8_t GimbalSmcUpdate(GimbalSmcState_t *s, const GimbalSmcConfig_t *c,
    float target, float angle, float speed, uint32_t now, float *out)
{
    return GimbalSmcUpdateTrajectory(s,c,target,angle,speed,now,NULL,out);
}

// 只有离散目标可以指定导数。不能让 NaN 进入限幅函数，否则可能被当成一个端点。
static uint8_t ValidTrajectory(const GimbalSmcTrajectory_t *input)
{
    return isfinite(input->rate_rad_s) && isfinite(input->accel_rad_s2) &&
        isfinite(input->rate_gain) && input->rate_gain >= 0.0f && input->rate_gain <= 1.0f &&
        isfinite(input->accel_gain) && input->accel_gain >= 0.0f && input->accel_gain <= 1.0f;
}

uint8_t GimbalSmcUpdateTrajectory(GimbalSmcState_t *s, const GimbalSmcConfig_t *c,
    float target, float angle, float speed, uint32_t now, const GimbalSmcTrajectory_t *input, float *out)
{
    if (out == NULL) return 0u;
    *out = 0.0f;
    if (s == NULL || !GimbalSmcConfigValid(c) || !isfinite(target) || !isfinite(angle) || !isfinite(speed) ||
        (input && (!c->sampled_target || !ValidTrajectory(input))))
    {GimbalSmcReset(s);return 0u;}
    const uint8_t external = input && input->rate_gain > 0.0f; // 不按速度是否等于 0 判断来源。
    if (!s->ready)
    {
        *s = (GimbalSmcState_t){.target=target,.speed=speed,.timestamp_ms=now,.ready=1u,
                                 .sampled_target=c->sampled_target, .external_rate=external};
        return 1u; // 首帧不对任意初始目标求导，不产生启动冲击。
    }
    const uint32_t elapsed = now-s->timestamp_ms;
    if (elapsed > c->max_dt_ms || s->sampled_target > 1u || s->external_rate > 1u || !isfinite(s->output) ||
        !isfinite(s->target) || !isfinite(s->target_rate) || !isfinite(s->speed))
    {
        GimbalSmcReset(s); // 旧数据过期或损坏，同毫秒也不能重用原输出。
        return 0u;
    }
    if (elapsed == 0u) {*out=s->output;return 1u;}
    const float dt = (float)elapsed*0.001f;
    const float alpha = dt/(c->rate_filter_s+dt); // 真实dt下的一阶速度平滑。
    // 两个来源的角度差不能当作一次运动。仅重建目标导数，保留反馈滤波和输出变化率的起点。
    const uint8_t changed = s->sampled_target != c->sampled_target || s->external_rate != external; // 对比上一次真正推进时间的计算拍。
    const float previous_rate = changed ? 0.0f : s->target_rate; // 交接时丢弃旧来源的速度。
    // 有同帧速度时取代角度差分；回到角度估算的首拍只重建起点。
    const float raw_rate = external ? input->rate_rad_s : (changed ? 0.0f : (target - s->target) / dt);
    if (!isfinite(raw_rate)) {GimbalSmcReset(s);return 0u;}
    const float target_rate = Bound(raw_rate,c->target_rate_max) * (external ? input->rate_gain : 1.0f); // 先限幅再缩放。
    const float rate = previous_rate + alpha * (target_rate - previous_rate); // 两类目标都保留平滑后的速度。
    // 离散角在两帧之间保持不变。对滤波速度再差分会把这些保持拍误当成持续制动。
    float acceleration = 0.0f;
    if (input)
        acceleration = Bound(input->accel_rad_s2,c->target_accel_max) * input->accel_gain; // rad/s²，下面还要乘驱动比例。
    else if (!c->sampled_target)
        acceleration = Bound((rate - previous_rate) / dt,c->target_accel_max); // 连续目标保留原来的估算。
    const float measured = s->speed+alpha*(speed-s->speed); // 抑制编码器速度量化噪声。
    const float error = target-angle;
    const float position = copysignf(fmaxf(fabsf(error)-c->angle_deadband_rad,0.0f),error);
    const float velocity = rate-measured; // 位置误差的导数与角度采用同一轴方向。
    const float surface = velocity+c->lambda*position;
    const float switching = Bound(surface/c->boundary_rate,1.0f); // 连续边界层避免零附近符号翻转。
    const float request = c->drive_gain*(acceleration+c->lambda*velocity+
        c->reach_gain*surface+c->switch_accel*switching);
    if (!isfinite(error) || !isfinite(surface) || !isfinite(request)) {GimbalSmcReset(s);return 0u;}
    const float limited = Bound(request,c->output_max);
    const float output = s->output+Bound(limited-s->output,c->output_slew_raw_s*dt);
    if (!isfinite(output)) {GimbalSmcReset(s);return 0u;}
    *s=(GimbalSmcState_t){target,rate,measured,output,now,1u,c->sampled_target,external}; // 所有计算成功后才更新历史。
    *out=output;
    return 1u;
}
