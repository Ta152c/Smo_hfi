#include "observer.h"
#include "observer_types.h"
#include <math.h>

void SMO_Init(void* ctx) {
    SMO_Context* smo = (SMO_Context*)ctx;
    smo->theta = 0;
    smo->omega = 0;
    smo->Est_Ialpha = 0;
    smo->Est_Ibeta  = 0;
    smo->Ealpha = 0;
    smo->Ebeta  = 0;

    // 默认电机参数，可在实际使用前修改
    smo->Ts = 0.0002f;  // 5kHz采样
    smo->Rs = 0.5f;
    smo->Ls = 0.001f;
    smo->Kslide = 0.5f;
    smo->LPF_B = 0.9f;
    smo->LPF_A = 0.1f;
}

void SMO_Update(void* ctx,
                float Ialpha, float Ibeta,
                float Ualpha, float Ubeta,
                float Vbus,
                Observer_Output* out) {
    SMO_Context* smo = (SMO_Context*)ctx;

    // 电流观测器
    smo->Est_Ialpha += smo->Ts * (-smo->Rs/smo->Ls * smo->Est_Ialpha + 1.0f/smo->Ls * (Ualpha - smo->Ealpha));
    smo->Est_Ibeta  += smo->Ts * (-smo->Rs/smo->Ls * smo->Est_Ibeta  + 1.0f/smo->Ls * (Ubeta  - smo->Ebeta));

    // 滑模
    float Ialpha_err = Ialpha - smo->Est_Ialpha;  // 修正符号
    float Ibeta_err  = Ibeta  - smo->Est_Ibeta;   // 修正符号

    // 滑模控制律
    float sat_alpha = (Ialpha_err > 0) ? smo->Kslide : -smo->Kslide;
    float sat_beta  = (Ibeta_err > 0) ? smo->Kslide : -smo->Kslide;

    // 反电动势估计
    smo->Ealpha += smo->LPF_A * (sat_alpha - smo->Ealpha);
    smo->Ebeta  += smo->LPF_A * (sat_beta  - smo->Ebeta);

    // 角度计算（修正符号）
    smo->theta = atan2f(smo->Ebeta, smo->Ealpha);

    // 角速度计算（使用低通滤波）
    float omega_raw = (smo->theta - out->theta) / smo->Ts;
    // 角度差处理（处理 2π 跳变）
    if (omega_raw > 100.0f) omega_raw -= 2*M_PI/smo->Ts;
    if (omega_raw < -100.0f) omega_raw += 2*M_PI/smo->Ts;
    // 低通滤波
    smo->omega = smo->omega * 0.95f + omega_raw * 0.05f;

    // 角度归一化
    if (smo->theta >= 2*M_PI) smo->theta -= 2*M_PI;
    if (smo->theta < 0) smo->theta += 2*M_PI;

    out->theta = smo->theta;
    out->omega = smo->omega;
}