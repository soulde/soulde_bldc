#ifndef SOULDE_FOC_CURRENT_REFERENCE_H
#define SOULDE_FOC_CURRENT_REFERENCE_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Update the d-axis reference for MTPA and field weakening. */
void update_current_reference(foc_t *foc, float dt);

#ifdef __cplusplus
}
#endif

#endif
