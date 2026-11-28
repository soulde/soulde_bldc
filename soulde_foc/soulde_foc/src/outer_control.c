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

static void set_torque_command(foc_t *foc, float torque) {
	float torque_constant = 1.5f * (float)foc->config.motor_pole_pairs *
			foc->config.motor_flux_linkage;
	if (torque_constant <= 0.0f) {
		trigger_fault(foc, FAULT_INVALID_MEASUREMENT);
		return;
	}
	foc->state.torque_command = torque;
	foc->state.iq_command = clamp_abs(torque / torque_constant,
			foc->state.current_limit);
	foc->state.iq_set = foc->state.iq_command;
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
		integral_limit = config->speed_integral_max;
		state->speed_integral = clamp_abs(state->speed_integral +
				error * config->speed_ki * dt, integral_limit);
		set_torque_command(foc, error * config->speed_kp +
				state->speed_integral);
		break;
	case CONTROL_MODE_POSITION:
		state->position = read_position();
		if (!isfinite(state->position)) {
			state->mechanical_position_valid = false;
			trigger_fault(foc, FAULT_INVALID_MEASUREMENT);
			return;
		}
		state->mechanical_position_valid = true;
		error = wrapped_error(state->position_set, state->position);
		integral_limit = config->position_integral_max;
		state->position_integral = clamp_abs(state->position_integral +
				error * config->position_ki * dt, integral_limit);
		float derivative = state->position_error_initialized ?
				(error - state->position_error_previous) / dt : 0.0f;
		set_torque_command(foc, error * config->position_kp +
				state->position_integral + config->position_kd * derivative);
		state->position_error_previous = error;
		state->position_error_initialized = true;
		break;
	case CONTROL_MODE_MIT: {
		state->position = read_position();
		if (!isfinite(state->position)) {
			state->mechanical_position_valid = false;
			trigger_fault(foc, FAULT_INVALID_MEASUREMENT);
			return;
		}
		state->mechanical_position_valid = true;
		float position_error = wrapped_error(state->mit_position_set,
				state->position);
		float mechanical_velocity = state->electrical_speed /
				(float)config->motor_pole_pairs;
		float velocity_error = state->mit_velocity_set - mechanical_velocity;
		float torque = config->mit_position_kp * position_error +
				config->mit_velocity_kd * velocity_error +
				state->mit_feedforward_torque;
		set_torque_command(foc, torque);
		break;
	}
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
