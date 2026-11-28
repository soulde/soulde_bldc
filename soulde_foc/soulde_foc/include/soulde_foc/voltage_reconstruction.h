#ifndef SOULDE_FOC_VOLTAGE_RECONSTRUCTION_H
#define SOULDE_FOC_VOLTAGE_RECONSTRUCTION_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

void reconstruct_phase_voltage(foc_t *foc, float dt);

#ifdef __cplusplus
}
#endif

#endif
