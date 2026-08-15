#include "soulde_foc/app.h"
#include "soulde_foc/foc.h"

#include <math.h>
#include <stddef.h>

static float clamp_abs(float value, float limit) {
	if (value > limit) {
		return limit;
	}
	if (value < -limit) {
		return -limit;
	}
	return value;
}

static bool can_start(const foc_t *foc) {
	return foc != NULL && foc->initialized && foc->fault == FAULT_NONE &&
			(foc->manager.state == MOTOR_DISABLED ||
			foc->manager.state == MOTOR_ENABLED);
}

static void reset_outer_control(foc_t *foc) {
	foc->state.torque_command = 0.0f;
	foc->state.speed_integral = 0.0f;
	foc->state.position_integral = 0.0f;
	foc->state.position_error_previous = 0.0f;
	foc->state.position_error_initialized = false;
}

void set_current(foc_t *foc, float current) {
	if (!can_start(foc)) {
		return;
	}

	foc->control_mode = CONTROL_MODE_CURRENT;
	reset_outer_control(foc);
	foc->state.id_command = 0.0f;
	foc->state.iq_command = clamp_abs(current, foc->state.current_limit);
	foc->state.id_set = 0.0f;
	foc->state.iq_set = foc->state.iq_command;
	enable_motor(foc);
}

void set_brake_current(foc_t *foc, float current) {
	if (!can_start(foc)) {
		return;
	}

	foc->control_mode = CONTROL_MODE_BRAKE;
	reset_outer_control(foc);
	foc->state.id_command = 0.0f;
	foc->state.iq_command = fabsf(clamp_abs(current,
			foc->state.current_limit));
	foc->state.id_set = 0.0f;
	foc->state.iq_set = foc->state.iq_command;
	enable_motor(foc);
}

void set_speed(foc_t *foc, float electrical_speed) {
	if (!can_start(foc) || foc->config.motor_flux_linkage <= 0.0f) {
		return;
	}
	if (foc->control_mode != CONTROL_MODE_SPEED) {
		reset_outer_control(foc);
	}
	foc->control_mode = CONTROL_MODE_SPEED;
	foc->state.id_command = 0.0f;
	foc->state.iq_command = 0.0f;
	foc->state.id_set = 0.0f;
	foc->state.iq_set = 0.0f;
	foc->state.speed_set = electrical_speed;
	enable_motor(foc);
}

void set_position(foc_t *foc, float position) {
	if (!can_start(foc) || foc->config.motor_flux_linkage <= 0.0f) {
		return;
	}
	if (foc->control_mode != CONTROL_MODE_POSITION) {
		reset_outer_control(foc);
	}
	foc->control_mode = CONTROL_MODE_POSITION;
	foc->state.id_command = 0.0f;
	foc->state.iq_command = 0.0f;
	foc->state.id_set = 0.0f;
	foc->state.iq_set = 0.0f;
	foc->state.position_set = position;
	enable_motor(foc);
}

void set_mit_control(foc_t *foc, float position, float velocity,
		float feedforward_torque) {
	if (!can_start(foc) || foc->config.motor_flux_linkage <= 0.0f) {
		return;
	}
	if (foc->control_mode != CONTROL_MODE_MIT) {
		reset_outer_control(foc);
	}
	foc->control_mode = CONTROL_MODE_MIT;
	foc->state.id_command = 0.0f;
	foc->state.iq_command = 0.0f;
	foc->state.id_set = 0.0f;
	foc->state.iq_set = 0.0f;
	foc->state.mit_position_set = position;
	foc->state.mit_velocity_set = velocity;
	foc->state.mit_feedforward_torque = feedforward_torque;
	enable_motor(foc);
}

void set_handbrake_current(foc_t *foc, float current) {
	if (!can_start(foc)) {
		return;
	}
	foc->control_mode = CONTROL_MODE_HANDBRAKE;
	reset_outer_control(foc);
	foc->state.id_command = 0.0f;
	foc->state.iq_command = clamp_abs(current, foc->state.current_limit);
	foc->state.id_set = 0.0f;
	foc->state.iq_set = clamp_abs(current, foc->state.current_limit);
	enable_motor(foc);
}

void set_openloop_current(foc_t *foc, float current, float electrical_speed) {
	if (!can_start(foc)) {
		return;
	}
	foc->control_mode = CONTROL_MODE_OPENLOOP;
	reset_outer_control(foc);
	foc->state.id_command = 0.0f;
	foc->state.iq_command = clamp_abs(current, foc->state.current_limit);
	foc->state.id_set = 0.0f;
	foc->state.iq_set = clamp_abs(current, foc->state.current_limit);
	foc->state.openloop_speed = electrical_speed;
	enable_motor(foc);
}

void set_openloop_phase(foc_t *foc, float current, float electrical_phase) {
	if (!can_start(foc)) {
		return;
	}
	foc->control_mode = CONTROL_MODE_OPENLOOP_PHASE;
	reset_outer_control(foc);
	foc->state.id_command = 0.0f;
	foc->state.iq_command = clamp_abs(current, foc->state.current_limit);
	foc->state.id_set = 0.0f;
	foc->state.iq_set = clamp_abs(current, foc->state.current_limit);
	foc->state.openloop_phase = electrical_phase;
	foc->state.openloop_speed = 0.0f;
	enable_motor(foc);
}

void release_motor(foc_t *foc) {
	if (foc == NULL) {
		return;
	}

	foc->control_mode = CONTROL_MODE_CURRENT;
	reset_outer_control(foc);
	foc->state.id_command = 0.0f;
	foc->state.iq_command = 0.0f;
	foc->state.id_set = 0.0f;
	foc->state.iq_set = 0.0f;
}

void stop_motor(foc_t *foc) {
	if (foc == NULL) {
		return;
	}

	disable_motor(foc);
}

void set_runtime_current_limit(foc_t *foc, float max_current) {
	if (foc == NULL || max_current <= 0.0f) {
		return;
	}

	foc->state.current_limit = fminf(max_current, foc->config.max_current);
	foc->state.id_command = clamp_abs(foc->state.id_command,
			foc->state.current_limit);
	foc->state.iq_command = clamp_abs(foc->state.iq_command,
			foc->state.current_limit);
	foc->state.id_set = clamp_abs(foc->state.id_set, foc->state.current_limit);
	foc->state.iq_set = clamp_abs(foc->state.iq_set, foc->state.current_limit);
}
