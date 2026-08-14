#ifndef SOULDE_FOC_OUTER_CONTROL_H
#define SOULDE_FOC_OUTER_CONTROL_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

void update_outer_control(foc_t *foc, float dt);

#ifdef __cplusplus
}
#endif

#endif
