#ifndef SOULDE_FOC_OUTPUT_STATE_H
#define SOULDE_FOC_OUTPUT_STATE_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

void update_output_state(foc_t *foc, float dt);

#ifdef __cplusplus
}
#endif

#endif
