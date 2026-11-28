#ifndef SOULDE_FOC_ROTOR_ESTIMATION_H
#define SOULDE_FOC_ROTOR_ESTIMATION_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

bool update_rotor_estimation(foc_t *foc, float dt);
void apply_hfi_injection(foc_t *foc);

#ifdef __cplusplus
}
#endif

#endif
