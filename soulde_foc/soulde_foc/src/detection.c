#include "soulde_foc/detection.h"
#include "soulde_foc/platform.h"
#include "soulde_foc/protection.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define PI 3.14159265359f
#define TWO_PI 6.28318530718f

static float normalize_phase(float phase) {
	phase = fmodf(phase, TWO_PI);
	return phase < 0.0f ? phase + TWO_PI : phase;
}

static float wrapped_delta(float current, float previous) {
	float delta = fmodf(current - previous, TWO_PI);
	if (delta > PI) {
		delta -= TWO_PI;
	} else if (delta < -PI) {
		delta += TWO_PI;
	}
	return delta;
}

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
			DETECT_PARAMETER_INDUCTANCE | DETECT_PARAMETER_FLUX_LINKAGE |
			DETECT_PARAMETER_HALL_TABLE | DETECT_PARAMETER_ENCODER;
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

static void begin_hall_detection(foc_t *foc) {
	foc->run_state = RUN_STATE_RUNNING;
	foc->control_mode = CONTROL_MODE_OPENLOOP;
	foc->state.openloop_phase = 0.0f;
	foc->state.openloop_speed = foc->config.detection_hall_speed;
	foc->state.id_set = 0.0f;
	foc->state.iq_set = fminf(foc->config.detection_hall_current,
			foc->state.current_limit);
	memset(foc->manager.detection_hall_sin, 0,
			sizeof(foc->manager.detection_hall_sin));
	memset(foc->manager.detection_hall_cos, 0,
			sizeof(foc->manager.detection_hall_cos));
	memset(foc->manager.detection_hall_samples, 0,
			sizeof(foc->manager.detection_hall_samples));
	for (uint32_t index = 0U; index < 8U; ++index) {
		foc->manager.detection_result.hall_table[index] = -1;
	}
	enter_detection_state(foc, DETECT_HALL_TABLE);
}

static void begin_encoder_detection(foc_t *foc) {
	foc->run_state = RUN_STATE_RUNNING;
	foc->control_mode = CONTROL_MODE_OPENLOOP_PHASE;
	foc->state.openloop_phase = 0.0f;
	foc->state.openloop_speed = 0.0f;
	foc->state.id_set = fminf(foc->config.detection_encoder_current,
			foc->state.current_limit);
	foc->state.iq_set = 0.0f;
	foc->manager.detection_axis = 0U;
	foc->manager.detection_position_delta = 0.0f;
	enter_detection_state(foc, DETECT_ENCODER);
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
		foc->manager.offset_tracking_initialized = false;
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
		} else if ((foc->manager.detection_result.requested_fields &
				DETECT_PARAMETER_FLUX_LINKAGE) != 0U) {
			begin_flux_detection(foc);
		} else if ((foc->manager.detection_result.requested_fields &
				DETECT_PARAMETER_HALL_TABLE) != 0U) {
			begin_hall_detection(foc);
		} else {
			begin_encoder_detection(foc);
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
			} else if ((foc->manager.detection_result.requested_fields &
					DETECT_PARAMETER_HALL_TABLE) != 0U) {
				begin_hall_detection(foc);
			} else if ((foc->manager.detection_result.requested_fields &
					DETECT_PARAMETER_ENCODER) != 0U) {
				begin_encoder_detection(foc);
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
		} else if ((foc->manager.detection_result.requested_fields &
				DETECT_PARAMETER_HALL_TABLE) != 0U) {
			begin_hall_detection(foc);
		} else if ((foc->manager.detection_result.requested_fields &
				DETECT_PARAMETER_ENCODER) != 0U) {
			begin_encoder_detection(foc);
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
				if ((foc->manager.detection_result.requested_fields &
						DETECT_PARAMETER_HALL_TABLE) != 0U) {
					begin_hall_detection(foc);
				} else if ((foc->manager.detection_result.requested_fields &
						DETECT_PARAMETER_ENCODER) != 0U) {
					begin_encoder_detection(foc);
				} else {
					enter_detection_state(foc, DETECT_VALIDATE);
				}
			}
		}
		break;
	case DETECT_HALL_TABLE: {
		uint8_t hall = 0U;
		if (read_hall_state(&hall) && hall > 0U && hall < 7U) {
			float phase = foc->state.openloop_phase;
			foc->manager.detection_hall_sin[hall] += sinf(phase);
			foc->manager.detection_hall_cos[hall] += cosf(phase);
			if (foc->manager.detection_hall_samples[hall] < UINT16_MAX) {
				foc->manager.detection_hall_samples[hall]++;
			}
		}
		float required_time = TWO_PI *
				(float)foc->config.detection_hall_rotations /
				foc->config.detection_hall_speed;
		if (foc->manager.detection_state_time >= required_time) {
			bool complete = true;
			bool sector_used[6] = {false, false, false, false, false, false};
			for (uint32_t state = 1U; state < 7U; ++state) {
				if (foc->manager.detection_hall_samples[state] <
						foc->config.detection_hall_min_samples) {
					complete = false;
					break;
				}
				float angle = atan2f(foc->manager.detection_hall_sin[state],
						foc->manager.detection_hall_cos[state]);
				if (angle < 0.0f) {
					angle += TWO_PI;
				}
				uint32_t sector = (uint32_t)lroundf(angle / (PI / 3.0f)) % 6U;
				if (sector_used[sector]) {
					complete = false;
					break;
				}
				sector_used[sector] = true;
				foc->manager.detection_result.hall_table[state] =
						(int8_t)sector;
			}
			if (complete) {
				foc->manager.detection_result.valid_fields |=
						DETECT_PARAMETER_HALL_TABLE;
				stop_detection_output(foc);
				if ((foc->manager.detection_result.requested_fields &
						DETECT_PARAMETER_ENCODER) != 0U) {
					begin_encoder_detection(foc);
				} else {
					enter_detection_state(foc, DETECT_VALIDATE);
				}
			} else if (foc->manager.detection_state_time >=
					foc->config.detection_hall_timeout) {
				fail_detection(foc, FAULT_DETECTION_FAILED);
			}
		}
		break;
	}
	case DETECT_ENCODER: {
		if (foc->manager.detection_state_time >=
				foc->config.detection_encoder_timeout) {
			fail_detection(foc, FAULT_DETECTION_FAILED);
			break;
		}
		float position = read_position();
		if (!isfinite(position)) {
			fail_detection(foc, FAULT_DETECTION_FAILED);
			break;
		}
		if (foc->manager.detection_axis == 0U) {
			if (foc->manager.detection_state_time >=
					foc->config.detection_encoder_settle_time) {
				foc->manager.detection_previous_position = position;
				foc->manager.detection_position_delta = 0.0f;
				foc->manager.detection_axis = 1U;
				foc->manager.detection_state_time = 0.0f;
				foc->control_mode = CONTROL_MODE_OPENLOOP;
				foc->state.id_set = 0.0f;
				foc->state.iq_set = fminf(
						foc->config.detection_encoder_current,
						foc->state.current_limit);
				foc->state.openloop_speed =
						foc->config.detection_encoder_speed;
			}
		} else {
			foc->manager.detection_position_delta += wrapped_delta(position,
					foc->manager.detection_previous_position);
			foc->manager.detection_previous_position = position;
			float electrical_travel = TWO_PI *
					(float)foc->config.detection_encoder_electrical_rotations;
			float rotation_time = electrical_travel /
					foc->config.detection_encoder_speed;
			if (foc->manager.detection_state_time >= rotation_time) {
				float mechanical_travel =
						fabsf(foc->manager.detection_position_delta);
				if (mechanical_travel <
						foc->config.detection_encoder_min_motion) {
					fail_detection(foc, FAULT_DETECTION_FAILED);
					break;
				}
				uint32_t pole_pairs = (uint32_t)lroundf(
						electrical_travel / mechanical_travel);
				if (pole_pairs == 0U || pole_pairs >
						foc->config.detection_encoder_max_pole_pairs) {
					fail_detection(foc, FAULT_DETECTION_FAILED);
					break;
				}
				bool inverted = foc->manager.detection_position_delta < 0.0f;
				float corrected_position = inverted ? -position : position;
				foc->manager.detection_result.motor_pole_pairs =
						(uint16_t)pole_pairs;
				foc->manager.detection_result.encoder_inverted = inverted;
				foc->manager.detection_result.encoder_electrical_offset =
						normalize_phase(foc->state.openloop_phase -
						corrected_position * (float)pole_pairs);
				foc->manager.detection_result.valid_fields |=
						DETECT_PARAMETER_ENCODER;
				stop_detection_output(foc);
				enter_detection_state(foc, DETECT_VALIDATE);
			}
		}
		break;
	}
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
		foc->manager.offset_tracking_initialized = false;
		break;
	default:
		fail_detection(foc, FAULT_DETECTION_FAILED);
		break;
	}
}
