#ifndef SOULDE_FOC_CURRENT_CONTROL_H
#define SOULDE_FOC_CURRENT_CONTROL_H

#include "types.h"

void control_current(foc_t *foc, float dt);
void limit_current_targets(foc_t *foc);

#endif
