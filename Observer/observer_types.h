#ifndef OBSERVER_TYPES_H
#define OBSERVER_TYPES_H

// HFI 私有数据
typedef struct {
    float theta;
    float omega;
    float injectAmp;
    float injectFreq; // 高频注入频率
    float filterAlpha;
    float Ialpha_prev;
    float Ibeta_prev;
} HFI_Context;

// SMO 私有数据
typedef struct {
    float theta;
    float omega;
    float Est_Ialpha;
    float Est_Ibeta;
    float Ealpha;
    float Ebeta;
    float Ts;
    float Rs;
    float Ls;
    float Kslide;
    float LPF_B;
    float LPF_A;
} SMO_Context;

#endif