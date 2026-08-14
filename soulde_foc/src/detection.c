#include "soulde_foc/detection.h"
#include "soulde_foc/platform.h"
#include "soulde_foc/protection.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static void enter_detection_state(foc_t *foc, detection_state_t state) {
	foc->manager.detection_state = state;
	foc->manager.detection_state_time = 0.0f;
}

static void stop_detection_output(foc_t *foc) {
	foc->state.id_set = 0.0f;
	foc->state.iq_set = 0.0f;
	foc->run_state = RUN_STATE_OFF;
	set_pwm_enabled(false);
}

static void fail_detection(foc_t *foc, fault_code_t fault) {
	foc->manager.detection_state = DETECT_FAILED;
	stop_detection_output(foc);
	trigger_fault(foc, fault);
}

bool request_parameter_detection(foc_t *foc, uint32_t fields) {
	const uint32_t supported = DETECT_PARAMETER_RESISTANCE;
	if (foc == NULL || !foc->initialized || foc->fault != FAULT_NONE ||
			foc->manager.state != MOTOR_DISABLED || fields == 0U ||
			(fields & ~supported) != 0U) {
		return false;
	}
	memset(&foc->manager.detection_result, 0,
			sizeof(foc->manager.detection_result));
	foc->manager.detection_result.requested_fields = fields;
	foc->manager.pending_events |= MOTOR_EVENT_DETECT;
	return true;
}

void cancel_parameter_detection(foc_t *foc) {
	if (foc != NULL && foc->manager.state == MOTOR_DETECTING) {
		foc->manager.pending_events |= MOTOR_EVENT_CANCEL;
	}
}

const detection_result_t *get_parameter_detection_result(const foc_t *foc) {
	return foc == NULL ? NULL : &foc->manager.detection_result;
}

void begin_parameter_detection(foc_t *foc) {
	if (foc == NULL) {
		return;
	}
	foc->manager.detection_sum = 0.0f;
	foc->manager.detection_samples = 0U;
	foc->control_mode = CONTROL_MODE_OPENLOOP_PHASE;
	foc->state.openloop_phase = 0.0f;
	foc->state.id_set = 0.0f;
	foc->state.iq_set = 0.0f;
	foc->run_state = RUN_STATE_OFF;
	enter_detection_state(foc, DETECT_PRECHECK);
	foc->manager.state = MOTOR_DETECTING;
	foc->manager.state_time = 0.0f;
}

void process_parameter_detection(foc_t *foc, float dt, bool cancel) {
	if (foc == NULL || dt <= 0.0f) {
		return;
	}
	foc->manager.detection_state_time += dt;
	if (cancel) {
		stop_detection_output(foc);
		enter_detection_state(foc, DETECT_CANCELLED);
		foc->manager.state = MOTOR_DISABLED;
		return;
	}

	switch (foc->manager.detection_state) {
	case DETECT_PRECHECK: {
		float bus_voltage = read_bus_voltage();
		if (!isfinite(bus_voltage) || bus_voltage < foc->config.min_bus_voltage ||
				bus_voltage > foc->config.max_bus_voltage) {
			fail_detection(foc, FAULT_DETECTION_FAILED);
			break;
		}
		foc->state.bus_voltage = bus_voltage;
		foc->state.id_set = fminf(foc->config.detection_resistance_current,
				foc->state.current_limit);
		foc->state.iq_set = 0.0f;
		foc->run_state = RUN_STATE_RUNNING;
		enter_detection_state(foc, DETECT_RESISTANCE_SETTLE);
		break;
	}
	case DETECT_RESISTANCE_SETTLE:
		if (foc->manager.detection_state_time >=
				foc->config.detection_settle_time) {
			foc->manager.detection_sum = 0.0f;
			foc->manager.detection_samples = 0U;
			enter_detection_state(foc, DETECT_RESISTANCE_MEASURE);
		}
		break;
	case DETECT_RESISTANCE_MEASURE:
		if (isfinite(foc->state.id) && isfinite(foc->state.vd) &&
				fabsf(foc->state.id) >= foc->config.detection_min_current) {
			foc->manager.detection_sum += fabsf(foc->state.vd / foc->state.id);
			foc->manager.detection_samples++;
		}
		if (foc->manager.detection_state_time >=
				foc->config.detection_measure_time) {
			if (foc->manager.detection_samples == 0U) {
				fail_detection(foc, FAULT_DETECTION_FAILED);
				break;
			}
			foc->manager.detection_result.motor_resistance =
					foc->manager.detection_sum /
					(float)foc->manager.detection_samples;
			foc->manager.detection_result.valid_fields |=
					DETECT_PARAMETER_RESISTANCE;
			stop_detection_output(foc);
			enter_detection_state(foc, DETECT_VALIDATE);
		}
		break;
	case DETECT_VALIDATE:
		if (!isfinite(foc->manager.detection_result.motor_resistance) ||
				foc->manager.detection_result.motor_resistance <= 0.0f ||
				foc->manager.detection_result.motor_resistance >
				foc->config.detection_max_resistance) {
			fail_detection(foc, FAULT_DETECTION_FAILED);
			break;
		}
		enter_detection_state(foc, DETECT_PERSIST);
		break;
	case DETECT_PERSIST:
		if (!persist_detected_parameters(&foc->manager.detection_result)) {
			fail_detection(foc, FAULT_DETECTION_PERSIST);
			break;
		}
		foc->manager.detection_result.success = true;
		enter_detection_state(foc, DETECT_COMPLETE);
		foc->manager.state = MOTOR_DISABLED;
		break;
	default:
		fail_detection(foc, FAULT_DETECTION_FAILED);
		break;
	}
}
