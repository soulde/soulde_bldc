#include "soulde_foc/outer_control.h"
#include "soulde_foc/platform.h"
#include "soulde_foc/protection.h"

#include <math.h>
#include <stddef.h>

#define PI 3.14159265359f
#define TWO_PI 6.28318530718f

static float clamp_abs(float value, float limit) {
	return fmaxf(-limit, fminf(value, limit));
}

static float normalize_phase(float phase) {
	phase = fmodf(phase, TWO_PI);
	return phase < 0.0f ? phase + TWO_PI : phase;
}

static float wrapped_error(float target, float measured) {
	float error = fmodf(target - measured, TWO_PI);
	if (error > PI) {
		error -= TWO_PI;
	} else if (error < -PI) {
		error += TWO_PI;
	}
	return error;
}

void update_outer_control(foc_t *foc, float dt) {
	if (foc == NULL || dt <= 0.0f) {
		return;
	}

	foc_state_data_t *state = &foc->state;
	const foc_config_t *config = &foc->config;
	float integral_limit;
	float error;

	switch (foc->control_mode) {
	case CONTROL_MODE_SPEED:
		error = state->speed_set - state->electrical_speed;
		integral_limit = fminf(config->speed_integral_max, state->current_limit);
		state->speed_integral = clamp_abs(state->speed_integral +
				error * config->speed_ki * dt, integral_limit);
		state->iq_set = clamp_abs(error * config->speed_kp +
				state->speed_integral, state->current_limit);
		state->iq_command = state->iq_set;
		break;
	case CONTROL_MODE_POSITION:
		state->position = read_position();
		if (!isfinite(state->position)) {
			trigger_fault(foc, FAULT_INVALID_MEASUREMENT);
			return;
		}
		error = wrapped_error(state->position_set, state->position);
		integral_limit = fminf(config->position_integral_max,
				state->current_limit);
		state->position_integral = clamp_abs(state->position_integral +
				error * config->position_ki * dt, integral_limit);
		float derivative = state->position_error_initialized ?
				(error - state->position_error_previous) / dt : 0.0f;
		state->iq_set = clamp_abs(error * config->position_kp +
				state->position_integral + config->position_kd * derivative,
				state->current_limit);
		state->iq_command = state->iq_set;
		state->position_error_previous = error;
		state->position_error_initialized = true;
		break;
	case CONTROL_MODE_HANDBRAKE:
		state->phase = 0.0f;
		state->electrical_speed = 0.0f;
		break;
	case CONTROL_MODE_OPENLOOP:
		state->openloop_phase = normalize_phase(state->openloop_phase +
				state->openloop_speed * dt);
		state->phase = state->openloop_phase;
		state->electrical_speed = state->openloop_speed;
		break;
	case CONTROL_MODE_OPENLOOP_PHASE:
		state->phase = normalize_phase(state->openloop_phase);
		state->electrical_speed = 0.0f;
		break;
	default:
		break;
	}
}
