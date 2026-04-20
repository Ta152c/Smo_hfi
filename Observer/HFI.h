#ifndef HFI_H
#define HFI_H

#include "Observer.h"
#include "observer_types.h"

void HFI_Init(HFI_Context* ctx);
void HFI_Update(HFI_Context* ctx,
                float Ialpha, float Ibeta,
                float Ualpha, float Ubeta,
                float Vbus,
                Observer_Output* out);

#endif // HFI_H