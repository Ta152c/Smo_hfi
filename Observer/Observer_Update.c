#include "Observer.h"
#include <math.h>

void MotorObserver_Update(MotorObserver* motorObs,
                          float Ialpha, float Ibeta,
                          float Ualpha, float Ubeta,
                          float Vbus,
                          float measuredSpeed) {
    // 平滑切换逻辑
    float alpha = SmoothStep(measuredSpeed, 
                            motorObs->speedThreshold - 2.0f, 
                            motorObs->speedThreshold + 2.0f);

    // 同时更新两个观测器
    Observer_Output hfi_out, smo_out;
    motorObs->hfi.Update(motorObs->hfi.context, Ialpha, Ibeta, Ualpha, Ubeta, Vbus, &hfi_out);
    motorObs->smo.Update(motorObs->smo.context, Ialpha, Ibeta, Ualpha, Ubeta, Vbus, &smo_out);

    // 平滑融合结果
    motorObs->output.theta = (1 - alpha) * hfi_out.theta + alpha * smo_out.theta;
    motorObs->output.omega = (1 - alpha) * hfi_out.omega + alpha * smo_out.omega;

    // 角度归一化
    if (motorObs->output.theta >= 2*M_PI) motorObs->output.theta -= 2*M_PI;
    if (motorObs->output.theta < 0) motorObs->output.theta += 2*M_PI;
}