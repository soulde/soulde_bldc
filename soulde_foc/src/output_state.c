#include "soulde_foc/output_state.h"

#include <math.h>
#include <stddef.h>

#define PI 3.14159265359f
#define TWO_PI 6.28318530718f

static float wrapped_delta(float current, float previous) {
	float delta = fmodf(current - previous, TWO_PI);
	if (delta > PI) {
		delta -= TWO_PI;
	} else if (delta < -PI) {
		delta += TWO_PI;
	}
	return delta;
}

void update_output_state(foc_t *foc, float dt) {
	if (foc == NULL || dt <= 0.0f) {
		return;
	}
	foc_state_data_t *state = &foc->state;
	const foc_config_t *config = &foc->config;
	state->output_velocity = state->electrical_speed /
			((float)config->motor_pole_pairs * config->gear_ratio);

	if (state->mechanical_position_valid) {
		if (!state->mechanical_position_initialized) {
			state->mechanical_position_accumulated = state->position;
			state->mechanical_position_initialized = true;
		} else {
			state->mechanical_position_accumulated += wrapped_delta(
					state->position, state->mechanical_position_previous);
		}
		state->mechanical_position_previous = state->position;
		state->output_position = state->mechanical_position_accumulated /
				config->gear_ratio;
	} else {
		state->output_position += state->output_velocity * dt;
	}

	float motor_torque = 1.5f * (float)config->motor_pole_pairs *
			(config->motor_flux_linkage * state->iq +
			(config->motor_ld - config->motor_lq) * state->id * state->iq);
	state->output_torque = motor_torque * config->gear_ratio;
}
