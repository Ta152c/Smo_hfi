#include "observer.h"
#include "observer_types.h"
#include <math.h>

// HFI私有数据

void HFI_Init(void* ctx) {
    HFI_Context* hfi = (HFI_Context*)ctx;
    hfi->theta = 0;
    hfi->omega = 0;
    hfi->injectAmp = 0.5f;    // 可调
    hfi->injectFreq = 200.0f; // Hz
    hfi->filterAlpha = 0.1f;  // LPF参数
    hfi->Ialpha_prev = 0;
    hfi->Ibeta_prev = 0;
}

#define TS          0.001f      // 系统采样时间 1ms
#define INJECT_FREQ 1000.0f     // 高频注入频率 Hz
#define INJECT_AMP  5.0f        // 高频注入幅值 V
#define LPF_A       0.1f        // 高频电流包络低通滤波系数
#define LPF_B       (1.0f - LPF_A)
#define K_THETA     50.0f       // 角度比例增益
#define OMEGA_MAX   500.0f      // 最大电角速度 rad/s

typedef struct {
    float theta;        // 估计角度
    float omega;        // 估计角速度
    float Ialpha_prev;
    float Ibeta_prev;
    float Ih_f;         // 滤波后的高频d轴电流
    float Iq_f;         // 滤波后的高频q轴电流
    float t;            // 注入时间计数
} HFI_Context;

void HFI_Init(void* ctx) {
    HFI_Context* hfi = (HFI_Context*)ctx;
    hfi->theta = 0.0f;
    hfi->omega = 0.0f;
    hfi->Ialpha_prev = 0.0f;
    hfi->Ibeta_prev = 0.0f;
    hfi->Ih_f = 0.0f;
    hfi->Iq_f = 0.0f;
    hfi->t = 0.0f;
}

void HFI_Update(void* ctx,
                float Ialpha, float Ibeta,
                float Ualpha, float Ubeta,
                float Vbus,
                Observer_Output* out)
{
    HFI_Context* hfi = (HFI_Context*)ctx;

    // 1. 更新时间
    hfi->t += TS;

    // 2. 高频注入信号（独立旋转）
    float Uh_alpha = INJECT_AMP * cosf(2.0f * M_PI * INJECT_FREQ * hfi->t);
    float Uh_beta  = INJECT_AMP * sinf(2.0f * M_PI * INJECT_FREQ * hfi->t);

    // 注入电压到电机模型（这里假设 Ualpha, Ubeta 已包含注入电压）
    // 3. 计算高频电流响应（差分）
    float dIalpha = Ialpha - hfi->Ialpha_prev;
    float dIbeta  = Ibeta - hfi->Ibeta_prev;

    // 4. 投影到 d/q 轴（基于当前估计角度）
    float Ih_raw =  dIalpha * cosf(hfi->theta) + dIbeta * sinf(hfi->theta);
    float Iq_raw = -dIalpha * sinf(hfi->theta) + dIbeta * cosf(hfi->theta);

    // 5. 滤波
    hfi->Ih_f = LPF_B * hfi->Ih_f + LPF_A * Ih_raw;
    hfi->Iq_f = LPF_B * hfi->Iq_f + LPF_A * Iq_raw;

    // 6. 角度误差
    float theta_err = K_THETA * hfi->Iq_f;

    // 7. 角速度积分并限幅
    hfi->omega += theta_err * TS;
    if(hfi->omega > OMEGA_MAX) hfi->omega = OMEGA_MAX;
    if(hfi->omega < -OMEGA_MAX) hfi->omega = -OMEGA_MAX;

    // 8. 角度积分
    hfi->theta += hfi->omega * TS;
    if(hfi->theta >= 2.0f*M_PI) hfi->theta -= 2.0f*M_PI;
    if(hfi->theta < 0.0f) hfi->theta += 2.0f*M_PI;

    // 9. 保存当前电流
    hfi->Ialpha_prev = Ialpha;
    hfi->Ibeta_prev  = Ibeta;

    // 10. 输出
    out->theta = hfi->theta;
    out->omega = hfi->omega;
}