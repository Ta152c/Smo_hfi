#include "Observer.h"

void MotorObserver_Init(MotorObserver* motorObs) {
    motorObs->hfi.Init(motorObs->hfi.context);
    motorObs->smo.Init(motorObs->smo.context);
    motorObs->current = &motorObs->hfi;
}