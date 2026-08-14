#include "soulde_foc/motor_state.h"
#include "soulde_foc/platform.h"
#include "soulde_foc/protection.h"

#include <stddef.h>

static float step_zero(float value, float step) {
	if (value > step) {
		return value - step;
	}
	if (value < -step) {
		return value + step;
	}
	return 0.0f;
}

static void enter_state(foc_t *foc, motor_state_t state) {
	foc->manager.state = state;
	foc->manager.state_time = 0.0f;
}

bool enable_motor(foc_t *foc) {
	if (foc == NULL || !foc->initialized || foc->fault != FAULT_NONE ||
			(foc->manager.state != MOTOR_DISABLED &&
			foc->manager.state != MOTOR_ENABLED)) {
		return false;
	}
	if (foc->manager.state == MOTOR_ENABLED) {
		return true;
	}
	foc->manager.pending_events |= MOTOR_EVENT_ENABLE;
	return true;
}

void disable_motor(foc_t *foc) {
	if (foc != NULL) {
		foc->manager.pending_events |= MOTOR_EVENT_DISABLE;
	}
}

bool request_bootloader(foc_t *foc, uint32_t magic) {
	if (foc == NULL || foc->manager.state != MOTOR_DISABLED || magic == 0U) {
		return false;
	}
	foc->manager.boot_magic = magic;
	foc->manager.pending_events |= MOTOR_EVENT_BOOT;
	return true;
}

motor_state_t get_motor_state(const foc_t *foc) {
	return foc == NULL ? MOTOR_UNINITIALIZED : foc->manager.state;
}

void motor_process(foc_t *foc, float dt) {
	if (foc == NULL || dt <= 0.0f || !foc->initialized) {
		return;
	}
	foc->manager.state_time += dt;
	if (foc->fault != FAULT_NONE) {
		enter_state(foc, MOTOR_FAULT_LATCHED);
		foc->manager.pending_events = MOTOR_EVENT_NONE;
		return;
	}

	uint32_t events = foc->manager.pending_events;
	foc->manager.pending_events = MOTOR_EVENT_NONE;
	if ((events & MOTOR_EVENT_DISABLE) != 0U &&
			(foc->manager.state == MOTOR_ENABLED ||
			foc->manager.state == MOTOR_STARTING)) {
		foc->manager.current_off_time = 0.0f;
		enter_state(foc, MOTOR_STOPPING);
	}

	switch (foc->manager.state) {
	case MOTOR_UNINITIALIZED:
	case MOTOR_CALIBRATING_OFFSETS:
		foc->run_state = RUN_STATE_OFF;
		set_pwm_enabled(false);
		break;
	case MOTOR_DISABLED:
		foc->run_state = RUN_STATE_OFF;
		set_pwm_enabled(false);
		if ((events & MOTOR_EVENT_BOOT) != 0U) {
			enter_state(foc, MOTOR_BOOT);
		} else if ((events & MOTOR_EVENT_ENABLE) != 0U) {
			foc->run_state = RUN_STATE_RUNNING;
			enter_state(foc, MOTOR_STARTING);
		}
		break;
	case MOTOR_STARTING:
		// Preserve the existing estimator startup behavior until the detailed
		// sensorless and HFI startup substates are implemented.
		enter_state(foc, MOTOR_ENABLED);
		break;
	case MOTOR_ENABLED:
		foc->run_state = RUN_STATE_RUNNING;
		break;
	case MOTOR_STOPPING:
		foc->state.id_set = step_zero(foc->state.id_set,
				foc->config.stop_current_ramp * dt);
		foc->state.iq_set = step_zero(foc->state.iq_set,
				foc->config.stop_current_ramp * dt);
		if (foc->state.id_set == 0.0f && foc->state.iq_set == 0.0f &&
				foc->state.current_abs <= foc->config.stop_current_threshold) {
			foc->manager.current_off_time += dt;
		} else {
			foc->manager.current_off_time = 0.0f;
		}
		if (foc->manager.current_off_time >= foc->config.current_off_delay) {
			foc->run_state = RUN_STATE_OFF;
			set_pwm_enabled(false);
			enter_state(foc, MOTOR_DISABLED);
		}
		break;
	case MOTOR_BOOT:
		foc->run_state = RUN_STATE_OFF;
		set_pwm_enabled(false);
		if (!write_boot_magic(foc->manager.boot_magic)) {
			trigger_fault(foc, FAULT_BOOT_REQUEST);
			break;
		}
		system_reset();
		trigger_fault(foc, FAULT_BOOT_REQUEST);
		break;
	case MOTOR_DETECTING:
		foc->run_state = RUN_STATE_OFF;
		set_pwm_enabled(false);
		break;
	case MOTOR_FAULT_LATCHED:
		foc->run_state = RUN_STATE_OFF;
		set_pwm_enabled(false);
		break;
	default:
		break;
	}
}
