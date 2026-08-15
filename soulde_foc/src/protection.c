#include "soulde_foc/protection.h"
#include "soulde_foc/platform.h"
#include "soulde_foc/platform_config.h"

#include <math.h>
#include <stddef.h>

void trigger_fault(foc_t *foc, fault_code_t fault) {
	if (foc == NULL || fault == FAULT_NONE) {
		return;
	}
	if (foc->fault == FAULT_NONE) {
		foc->fault = fault;
	}
	foc->run_state = RUN_STATE_OFF;
	foc->manager.state = MOTOR_FAULT_LATCHED;
	foc->control_mode = CONTROL_MODE_NONE;
	foc->state.id_set = 0.0f;
	foc->state.iq_set = 0.0f;
	foc->state.output_torque = 0.0f;
	uint32_t zero_duty[3] = {0U, 0U, 0U};
	write_pwm_duty(zero_duty, PWM_PERIOD_TICKS);
	set_pwm_enabled(false);
	notify_fault(foc->fault);
}

bool check_protection(foc_t *foc) {
	if (foc == NULL || foc->fault != FAULT_NONE) {
		return false;
	}

	float voltage = foc->state.bus_voltage;
	if (!isfinite(voltage) || !isfinite(foc->state.phase_current[0]) ||
			!isfinite(foc->state.phase_current[1]) ||
			!isfinite(foc->state.phase_current[2])) {
		trigger_fault(foc, FAULT_INVALID_MEASUREMENT);
		return false;
	}
	if (voltage < foc->config.min_bus_voltage) {
		trigger_fault(foc, FAULT_UNDER_VOLTAGE);
		return false;
	}
	if (voltage > foc->config.max_bus_voltage) {
		trigger_fault(foc, FAULT_OVER_VOLTAGE);
		return false;
	}

	float max_phase_current = fmaxf(fabsf(foc->state.phase_current[0]),
			fmaxf(fabsf(foc->state.phase_current[1]),
					fabsf(foc->state.phase_current[2])));
	if (max_phase_current > foc->config.absolute_max_motor_current) {
		trigger_fault(foc, FAULT_MOTOR_OVER_CURRENT);
		return false;
	}
	return true;
}

fault_code_t get_fault(const foc_t *foc) {
	return foc == NULL ? FAULT_INVALID_MEASUREMENT : foc->fault;
}

bool clear_fault(foc_t *foc) {
	if (foc == NULL || !foc->initialized || foc->run_state != RUN_STATE_OFF) {
		return false;
	}
	float voltage = read_bus_voltage();
	if (!isfinite(voltage) || voltage < foc->config.min_bus_voltage ||
			voltage > foc->config.max_bus_voltage) {
		return false;
	}
	foc->state.bus_voltage = voltage;
	foc->fault = FAULT_NONE;
	foc->manager.state = MOTOR_DISABLED;
	foc->manager.offset_tracking_initialized = false;
	return true;
}
