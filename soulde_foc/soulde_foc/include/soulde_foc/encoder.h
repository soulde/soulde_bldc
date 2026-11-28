#ifndef SOULDE_FOC_ENCODER_H
#define SOULDE_FOC_ENCODER_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

float correct_encoder_position(const encoder_calibration_t *calibration,
		float position);
bool dual_encoder_config_valid(const dual_encoder_config_t *config);
bool decode_absolute_position(const dual_encoder_config_t *config,
		float encoder_a, float encoder_b, float *position);

#ifdef __cplusplus
}
#endif

#endif
