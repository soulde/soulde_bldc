#ifndef SOULDE_FOC_H
#define SOULDE_FOC_H

#include <stdbool.h>
#include "platform_config.h"
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

void foc_default_config(foc_config_t *config);
bool foc_init(foc_t *foc, const foc_config_t *config);
void foc_reset(foc_t *foc);

/* Module APIs are included here so this remains the single aggregate header. */
#include "app.h"
#include "can_protocol.h"
#include "current_control.h"
#include "current_reference.h"
#include "current_sample.h"
#include "detection.h"
#include "outer_control.h"
#include "output_state.h"
#include "rotor_estimation.h"
#include "host_parameters.h"
#include "modulation.h"
#include "motor_state.h"
#include "protection.h"
#include "transforms.h"
#include "voltage_reconstruction.h"

#ifdef __cplusplus
}
#endif

#endif
