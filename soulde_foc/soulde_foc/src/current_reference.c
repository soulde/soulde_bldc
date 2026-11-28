#include "soulde_foc/current_reference.h"

#include <math.h>
#include <stddef.h>

static float clamp(float value, float minimum, float maximum) {
	return fmaxf(minimum, fminf(value, maximum));
}

static float step_towards(float value, float target, float step) {
	if (value < target) {
		return fminf(value + step, target);
	}
	return fmaxf(value - step, target);
}

static bool current_reference_active(const foc_t *foc) {
	return foc->manager.state == MOTOR_ENABLED &&
			(foc->control_mode == CONTROL_MODE_CURRENT ||
			foc->control_mode == CONTROL_MODE_BRAKE ||
			foc->control_mode == CONTROL_MODE_SPEED ||
			foc->control_mode == CONTROL_MODE_POSITION ||
			foc->control_mode == CONTROL_MODE_MIT);
}

static void apply_mtpa(foc_t *foc) {
	float saliency = foc->config.motor_lq - foc->config.motor_ld;
	if (foc->config.mtpa_mode == MTPA_DISABLED || saliency == 0.0f) {
		foc->state.mtpa_current = 0.0f;
		return;
	}

	float iq_reference = foc->state.iq_set;
	if (foc->config.mtpa_mode == MTPA_IQ_MEASURED) {
		iq_reference = copysignf(fminf(fabsf(iq_reference),
				fabsf(foc->state.iq_filter)), iq_reference);
	}
	float flux = foc->config.motor_flux_linkage;
	float id = (flux - sqrtf(flux * flux +
			8.0f * saliency * saliency * iq_reference * iq_reference)) /
			(4.0f * saliency);
	foc->state.mtpa_current = id;
	foc->state.id_set = id;
	foc->state.iq_set = copysignf(sqrtf(fmaxf(0.0f,
			foc->state.iq_set * foc->state.iq_set - id * id)),
			foc->state.iq_set);
}

static void update_field_weakening(foc_t *foc, float dt) {
	float target = 0.0f;
	float duty_start = foc->config.field_weakening_duty_start *
			foc->config.max_duty;
	bool mode_enabled = foc->control_mode == CONTROL_MODE_CURRENT ||
			foc->control_mode == CONTROL_MODE_BRAKE ||
			foc->control_mode == CONTROL_MODE_SPEED ||
			foc->state.field_weakening_current > 0.001f;
	if (foc->config.field_weakening_enabled && mode_enabled &&
			foc->state.duty_abs_filtered > duty_start &&
			foc->config.max_duty > duty_start) {
		float maximum = foc->config.field_weakening_max_current;
		if (foc->config.field_weakening_backoff > 0.001f && maximum > 0.0f) {
			float error = copysignf(1.0f, foc->state.electrical_speed) *
					(foc->state.iq - foc->state.iq_set) / maximum;
			error = clamp(error * foc->config.field_weakening_backoff,
					0.0f, 1.0f);
			maximum *= 1.0f - error;
		}
		target = maximum * (foc->state.duty_abs_filtered - duty_start) /
				(foc->config.max_duty - duty_start);
	}

	if (foc->config.field_weakening_ramp_time < dt) {
		foc->state.field_weakening_current = target;
	} else {
		float step = dt / foc->config.field_weakening_ramp_time *
				foc->config.field_weakening_max_current;
		foc->state.field_weakening_current = step_towards(
				foc->state.field_weakening_current, target, step);
	}
	foc->state.voltage_utilization = foc->config.max_duty > 0.0f ?
			foc->state.duty_abs_filtered / foc->config.max_duty : 0.0f;
}

void update_current_reference(foc_t *foc, float dt) {
	if (foc == NULL || dt <= 0.0f) {
		return;
	}
	if (!current_reference_active(foc)) {
		foc->state.mtpa_current = 0.0f;
		foc->state.field_weakening_current = 0.0f;
		foc->state.voltage_utilization = 0.0f;
		return;
	}

	foc->state.id_set = foc->state.id_command;
	foc->state.iq_set = foc->state.iq_command;
	if (foc->control_mode == CONTROL_MODE_BRAKE) {
		foc->state.iq_set = -copysignf(fabsf(foc->state.iq_set),
				foc->state.electrical_speed);
	}
	apply_mtpa(foc);
	update_field_weakening(foc, dt);
	foc->state.id_set = fminf(foc->state.id_set,
			-foc->state.field_weakening_current);
	foc->state.iq_set -= copysignf(
			foc->state.field_weakening_current *
			foc->config.field_weakening_q_current_factor,
			foc->state.mod_q_filter);
}
