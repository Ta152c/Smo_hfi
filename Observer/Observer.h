#ifndef OBSERVER_H
#define OBSERVER_H

#include <stdbool.h>

// 输出结构体
typedef struct {
    float theta;    // 电角度 [rad]
    float omega;    // 电角速度 [rad/s]
} Observer_Output;

// 所有观测器必须遵守的接口
typedef struct {
    void (*Init)(void* context);
    void (*Update)(void* context,
                   float Ialpha, float Ibeta,
                   float Ualpha, float Ubeta,
                   float Vbus,
                   Observer_Output* out);
    void* context; // 指向具体算法私有数据
} Observer_t;

// 电机观测器大结构体
typedef struct {
    Observer_t* current;   // 当前使用的观测器
    Observer_t hfi;         // 高频注入观测器
    Observer_t smo;         // 滑膜观测器
    float speedThreshold;   // 切换阈值（rad/s）
    Observer_Output output; // 最新观测结果
} MotorObserver;

// 平滑切换函数（内联）
static inline float SmoothStep(float speed, float s0, float s1) {
    if (speed <= s0) return 0.0f;
    if (speed >= s1) return 1.0f;
    float t = (speed - s0) / (s1 - s0);
    return t*t*(3 - 2*t); // smoothstep
}

// 框架接口
void MotorObserver_Init(MotorObserver* motorObs);
void MotorObserver_Update(MotorObserver* motorObs,
                          float Ialpha, float Ibeta,
                          float Ualpha, float Ubeta,
                          float Vbus,
                          float measuredSpeed);

#endif // OBSERVER_H