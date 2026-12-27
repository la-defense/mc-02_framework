/** @file gimbal_smc.c
 * @brief 线性滑模面与饱和趋近项；按真实dt估计目标导数，限制启动和换向输出。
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
    return c->max_dt_ms > 0u && c->max_dt_ms <= 50u;
}
void GimbalSmcReset(GimbalSmcState_t *s) {if (s != NULL) memset(s,0,sizeof(*s));}
uint8_t GimbalSmcUpdate(GimbalSmcState_t *s, const GimbalSmcConfig_t *c,
    float target, float angle, float speed, uint32_t now, float *out)
{
    if (out == NULL) return 0u;
    *out = 0.0f;
    if (s == NULL || !GimbalSmcConfigValid(c) || !isfinite(target) || !isfinite(angle) || !isfinite(speed))
    {GimbalSmcReset(s);return 0u;}
    if (!s->ready)
    {
        *s = (GimbalSmcState_t){.target=target,.speed=speed,.timestamp_ms=now,.ready=1u};
        return 1u; // 首帧不对任意初始目标求导，不产生启动冲击。
    }
    const uint32_t elapsed = now-s->timestamp_ms;
    if (elapsed > c->max_dt_ms || !isfinite(s->output) || !isfinite(s->target) || !isfinite(s->target_rate) || !isfinite(s->speed)) {GimbalSmcReset(s);return 0u;}
    if (elapsed == 0u) {*out=s->output;return 1u;}
    const float dt = (float)elapsed*0.001f;
    const float alpha = dt/(c->rate_filter_s+dt); // 真实dt下的一阶速度平滑。
    const float raw_rate = (target-s->target)/dt;
    if (!isfinite(raw_rate)) {GimbalSmcReset(s);return 0u;}
    const float target_rate = Bound(raw_rate,c->target_rate_max); // 目标阶跃不能形成无界导数。
    const float rate = s->target_rate+alpha*(target_rate-s->target_rate);
    const float acceleration = Bound((rate-s->target_rate)/dt,c->target_accel_max);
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
    *s=(GimbalSmcState_t){target,rate,measured,output,now,1u}; // 所有计算成功后才更新历史。
    *out=output;
    return 1u;
}
