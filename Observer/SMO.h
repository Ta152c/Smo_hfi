#ifndef SMO_H
#define SMO_H

#include "Observer.h"
#include "observer_types.h"

void SMO_Init(SMO_Context* ctx);
void SMO_Update(SMO_Context* ctx,
                float Ialpha, float Ibeta,
                float Ualpha, float Ubeta,
                float Vbus,
                Observer_Output* out);

#endif // SMO_H