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
	const uint32_t supported = DETECT_PARAMETER_RESISTANCE |
			DETECT_PARAMETER_INDUCTANCE | DETECT_PARAMETER_FLUX_LINKAGE;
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

static void begin_inductance_detection(foc_t *foc) {
	foc->run_state = RUN_STATE_RUNNING;
	foc->manager.detection_sum = 0.0f;
	foc->manager.detection_sum_secondary = 0.0f;
	foc->manager.detection_samples = 0U;
	foc->manager.detection_samples_secondary = 0U;
	foc->manager.detection_cycles = 0U;
	foc->manager.detection_axis = 0U;
	foc->manager.detection_step_high = true;
	foc->manager.detection_previous_current = 0.0f;
	foc->state.id_set = fminf(foc->config.detection_inductance_current,
			foc->state.current_limit);
	foc->state.iq_set = 0.0f;
	enter_detection_state(foc, DETECT_INDUCTANCE);
}

static void begin_flux_detection(foc_t *foc) {
	foc->run_state = RUN_STATE_RUNNING;
	foc->manager.detection_sum = 0.0f;
	foc->manager.detection_samples = 0U;
	foc->manager.detection_axis = 0U;
	foc->control_mode = CONTROL_MODE_OPENLOOP;
	foc->state.openloop_phase = 0.0f;
	foc->state.openloop_speed = 0.0f;
	foc->state.id_set = 0.0f;
	foc->state.iq_set = fminf(foc->config.detection_flux_current,
			foc->state.current_limit);
	enter_detection_state(foc, DETECT_FLUX_LINKAGE);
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
		foc->run_state = RUN_STATE_RUNNING;
		if ((foc->manager.detection_result.requested_fields &
				DETECT_PARAMETER_RESISTANCE) != 0U) {
			foc->state.id_set = fminf(
					foc->config.detection_resistance_current,
					foc->state.current_limit);
			foc->state.iq_set = 0.0f;
			enter_detection_state(foc, DETECT_RESISTANCE_SETTLE);
		} else if ((foc->manager.detection_result.requested_fields &
				DETECT_PARAMETER_INDUCTANCE) != 0U) {
			begin_inductance_detection(foc);
		} else {
			begin_flux_detection(foc);
		}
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
			if ((foc->manager.detection_result.requested_fields &
					DETECT_PARAMETER_INDUCTANCE) != 0U) {
				begin_inductance_detection(foc);
			} else if ((foc->manager.detection_result.requested_fields &
					DETECT_PARAMETER_FLUX_LINKAGE) != 0U) {
				begin_flux_detection(foc);
			} else {
				stop_detection_output(foc);
				enter_detection_state(foc, DETECT_VALIDATE);
			}
		}
		break;
	case DETECT_INDUCTANCE:
		if (foc->manager.detection_state_time >=
				foc->config.detection_inductance_step_time) {
			bool q_axis = foc->manager.detection_axis != 0U;
			float current = q_axis ? foc->state.iq : foc->state.id;
			float voltage = q_axis ? foc->state.vq : foc->state.vd;
			float resistance =
					(foc->manager.detection_result.valid_fields &
					DETECT_PARAMETER_RESISTANCE) != 0U ?
					foc->manager.detection_result.motor_resistance :
					foc->config.motor_resistance;
			float di_dt = (current -
					foc->manager.detection_previous_current) /
					foc->config.detection_inductance_step_time;
			float inductance = fabsf((voltage - resistance * current) / di_dt);
			if (isfinite(inductance) &&
					fabsf(di_dt) >= foc->config.detection_min_didt &&
					inductance > 0.0f &&
					inductance <= foc->config.detection_max_inductance) {
				if (q_axis) {
					foc->manager.detection_sum_secondary += inductance;
					foc->manager.detection_samples_secondary++;
				} else {
					foc->manager.detection_sum += inductance;
					foc->manager.detection_samples++;
				}
			}
			foc->manager.detection_previous_current = current;
			foc->manager.detection_step_high =
					!foc->manager.detection_step_high;
			float target = foc->manager.detection_step_high ?
					fminf(foc->config.detection_inductance_current,
					foc->state.current_limit) : 0.0f;
			foc->state.id_set = q_axis ? 0.0f : target;
			foc->state.iq_set = q_axis ? target : 0.0f;
			foc->manager.detection_cycles++;
			foc->manager.detection_state_time = 0.0f;
			if (foc->manager.detection_cycles >=
					2U * foc->config.detection_inductance_cycles) {
				if (!q_axis) {
					foc->manager.detection_axis = 1U;
					foc->manager.detection_cycles = 0U;
					foc->manager.detection_step_high = true;
					foc->manager.detection_previous_current = 0.0f;
					foc->state.id_set = 0.0f;
					foc->state.iq_set = fminf(
							foc->config.detection_inductance_current,
							foc->state.current_limit);
				} else if (foc->manager.detection_samples > 0U &&
						foc->manager.detection_samples_secondary > 0U) {
					foc->manager.detection_result.motor_ld =
							foc->manager.detection_sum /
							(float)foc->manager.detection_samples;
					foc->manager.detection_result.motor_lq =
							foc->manager.detection_sum_secondary /
							(float)foc->manager.detection_samples_secondary;
					foc->manager.detection_result.valid_fields |=
							DETECT_PARAMETER_INDUCTANCE;
					stop_detection_output(foc);
					enter_detection_state(foc, DETECT_SALIENCY);
				} else {
					fail_detection(foc, FAULT_DETECTION_FAILED);
				}
			}
		}
		break;
	case DETECT_SALIENCY:
		if (!isfinite(foc->manager.detection_result.motor_ld) ||
				!isfinite(foc->manager.detection_result.motor_lq) ||
				foc->manager.detection_result.motor_ld <= 0.0f ||
				foc->manager.detection_result.motor_lq <= 0.0f ||
				foc->manager.detection_result.motor_ld >
				foc->config.detection_max_inductance ||
				foc->manager.detection_result.motor_lq >
				foc->config.detection_max_inductance) {
			fail_detection(foc, FAULT_DETECTION_FAILED);
			break;
		}
		if ((foc->manager.detection_result.requested_fields &
				DETECT_PARAMETER_FLUX_LINKAGE) != 0U) {
			begin_flux_detection(foc);
		} else {
			enter_detection_state(foc, DETECT_VALIDATE);
		}
		break;
	case DETECT_FLUX_LINKAGE:
		if (foc->manager.detection_axis == 0U) {
			float ramp = fminf(1.0f, foc->manager.detection_state_time /
					foc->config.detection_flux_ramp_time);
			foc->state.openloop_speed = foc->config.detection_flux_speed * ramp;
			if (ramp >= 1.0f) {
				foc->manager.detection_axis = 1U;
				foc->manager.detection_state_time = 0.0f;
			}
		} else if (foc->manager.detection_axis == 1U) {
			foc->state.openloop_speed = foc->config.detection_flux_speed;
			if (foc->manager.detection_state_time >=
					foc->config.detection_flux_settle_time) {
				foc->manager.detection_axis = 2U;
				foc->manager.detection_sum = 0.0f;
				foc->manager.detection_samples = 0U;
				foc->manager.detection_state_time = 0.0f;
			}
		} else {
			float speed = foc->state.electrical_speed;
			float resistance =
					(foc->manager.detection_result.valid_fields &
					DETECT_PARAMETER_RESISTANCE) != 0U ?
					foc->manager.detection_result.motor_resistance :
					foc->config.motor_resistance;
			float ld = (foc->manager.detection_result.valid_fields &
					DETECT_PARAMETER_INDUCTANCE) != 0U ?
					foc->manager.detection_result.motor_ld : foc->config.motor_ld;
			if (isfinite(speed) && isfinite(foc->state.vq) &&
					isfinite(foc->state.iq) && isfinite(foc->state.id) &&
					fabsf(speed) >= foc->config.detection_flux_min_speed) {
				float flux = fabsf((foc->state.vq -
						resistance * foc->state.iq) / speed -
						ld * foc->state.id);
				if (isfinite(flux) && flux > 0.0f &&
						flux <= foc->config.detection_max_flux_linkage) {
					foc->manager.detection_sum += flux;
					foc->manager.detection_samples++;
				}
			}
			if (foc->manager.detection_state_time >=
					foc->config.detection_flux_measure_time) {
				if (foc->manager.detection_samples == 0U) {
					fail_detection(foc, FAULT_DETECTION_FAILED);
					break;
				}
				foc->manager.detection_result.motor_flux_linkage =
						foc->manager.detection_sum /
						(float)foc->manager.detection_samples;
				foc->manager.detection_result.valid_fields |=
						DETECT_PARAMETER_FLUX_LINKAGE;
				stop_detection_output(foc);
				enter_detection_state(foc, DETECT_VALIDATE);
			}
		}
		break;
	case DETECT_VALIDATE:
		if (((foc->manager.detection_result.requested_fields &
				DETECT_PARAMETER_RESISTANCE) != 0U &&
				(!isfinite(foc->manager.detection_result.motor_resistance) ||
				foc->manager.detection_result.motor_resistance <= 0.0f ||
				foc->manager.detection_result.motor_resistance >
				foc->config.detection_max_resistance)) ||
				foc->manager.detection_result.valid_fields !=
				foc->manager.detection_result.requested_fields) {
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
