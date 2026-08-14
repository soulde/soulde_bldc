#include "soulde_foc/current_reference.h"

#include <math.h>
#include <stddef.h>

#define ONE_BY_SQRT3 0.57735026919f

static bool torque_control_active(const foc_t *foc) {
	return foc->manager.state == MOTOR_ENABLED &&
			(foc->control_mode == CONTROL_MODE_CURRENT ||
			foc->control_mode == CONTROL_MODE_BRAKE ||
			foc->control_mode == CONTROL_MODE_SPEED ||
			foc->control_mode == CONTROL_MODE_POSITION);
}

static float mtpa_current(const foc_t *foc) {
	float saliency = foc->config.motor_lq - foc->config.motor_ld;
	if (!foc->config.mtpa_enabled || saliency <= 0.0f ||
			foc->config.motor_flux_linkage <= 0.0f) {
		return 0.0f;
	}

	float flux = foc->config.motor_flux_linkage;
	float iq = foc->state.iq_set;
	float root = sqrtf(flux * flux + 8.0f * saliency * saliency * iq * iq);
	return fmaxf(-foc->config.mtpa_max_current,
			(flux - root) / (4.0f * saliency));
}

static void update_field_weakening(foc_t *foc, float dt) {
	float max_voltage = ONE_BY_SQRT3 * foc->config.max_duty *
			foc->config.overmod_factor * foc->state.bus_voltage;
	foc->state.voltage_utilization = max_voltage > 0.0f ?
			hypotf(foc->state.vd, foc->state.vq) / max_voltage : 0.0f;

	bool active = foc->config.field_weakening_enabled &&
			fabsf(foc->state.electrical_speed) >=
			foc->config.field_weakening_start_speed;
	if (active) {
		float error = foc->state.voltage_utilization -
				foc->config.field_weakening_voltage_fraction;
		foc->state.field_weakening_current +=
				foc->config.field_weakening_gain * error * dt;
		foc->state.field_weakening_current = fminf(
				foc->config.field_weakening_max_current,
				fmaxf(0.0f, foc->state.field_weakening_current));
	} else {
		foc->state.field_weakening_current = fmaxf(0.0f,
				foc->state.field_weakening_current -
				foc->config.field_weakening_ramp_down * dt);
	}
}

void update_current_reference(foc_t *foc, float dt) {
	if (foc == NULL || dt <= 0.0f) {
		return;
	}
	if (!torque_control_active(foc)) {
		foc->state.mtpa_current = 0.0f;
		foc->state.field_weakening_current = 0.0f;
		foc->state.voltage_utilization = 0.0f;
		return;
	}

	foc->state.mtpa_current = mtpa_current(foc);
	update_field_weakening(foc, dt);
	foc->state.id_set = foc->state.mtpa_current -
			foc->state.field_weakening_current;
}
