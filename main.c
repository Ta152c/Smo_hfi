#include "Observer.h"
#include "HFI.h"
#include "SMO.h"
#include <stdio.h>

int main(void) {
    MotorObserver motorObs;

    static HFI_Context hfiCtx;
    motorObs.hfi.context = &hfiCtx;
    motorObs.hfi.Init = (void(*)(void*))HFI_Init;
    motorObs.hfi.Update = (void(*)(void*,float,float,float,float,float,Observer_Output*))HFI_Update;

    static SMO_Context smoCtx;
    motorObs.smo.context = &smoCtx;
    motorObs.smo.Init = (void(*)(void*))SMO_Init;
    motorObs.smo.Update = (void(*)(void*,float,float,float,float,float,Observer_Output*))SMO_Update;

    motorObs.speedThreshold = 10.0f;
    MotorObserver_Init(&motorObs);

    for(int i=0; i<100; i++) {
        float Ialpha = 0.1f, Ibeta = 0.1f;
        float Ualpha = 0.2f, Ubeta = 0.2f;
        float Vbus = 310.0f;
        float speed = (i < 50) ? 5.0f : 15.0f;

        MotorObserver_Update(&motorObs, Ialpha, Ibeta, Ualpha, Ubeta, Vbus, speed);

        printf("Step %d: theta=%.3f omega=%.3f\n",
               i, motorObs.output.theta, motorObs.output.omega);
    }
    return 0;
}