#ifndef CURRENT_SAMPLE_H
#define CURRENT_SAMPLE_H

#include <stdbool.h>
#include "types.h"

void current_sample_isr(foc_t *foc, float dt);
/** Slowly update all four ADC offsets while the motor is disabled. */
void track_current_offsets(foc_t *foc, float dt);
bool convert_current_samples(const current_offsets_t *offsets,
		current_pair_t pair, const float raw[2], float current[3]);
current_pair_t select_current_pair(const uint32_t duty[3]);

#endif
