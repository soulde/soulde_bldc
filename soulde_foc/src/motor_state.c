#include "soulde_foc/motor_state.h"
#include "soulde_foc/current_sample.h"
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

static float phase_error(float target, float phase) {
	float error = normalize_phase(target - phase);
	return error > PI ? error - TWO_PI : error;
}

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
	if (state == MOTOR_DISABLED) {
		foc->state.output_torque = 0.0f;
		foc->manager.offset_tracking_initialized = false;
		foc->manager.offset_tracking_time = 0.0f;
	}
}

static void begin_start(foc_t *foc) {
	foc->manager.start_state = foc->config.angle_source ==
			ANGLE_SOURCE_SENSORLESS ? START_ALIGN : START_SENSOR_CHECK;
	foc->manager.hfi_start_state = foc->config.angle_source == ANGLE_SOURCE_HFI ?
			HFI_START_PRECHECK : HFI_START_OFF;
	foc->manager.sensor_valid_samples = 0U;
	foc->manager.start_id_target = foc->state.id_set;
	foc->manager.start_iq_target = foc->state.iq_set;
	foc->manager.start_phase = 0.0f;
	foc->manager.start_speed = 0.0f;
	foc->manager.start_state_time = 0.0f;
	foc->manager.observer_valid_time = 0.0f;
	foc->manager.observer_blend = 0.0f;
	foc->manager.hfi_state_time = 0.0f;
	foc->manager.hfi_valid_time = 0.0f;
	foc->manager.start_direction = foc->state.iq_set < 0.0f ? -1.0f : 1.0f;
	if (foc->control_mode == CONTROL_MODE_SPEED && foc->state.speed_set < 0.0f) {
		foc->manager.start_direction = -1.0f;
	}
	foc->state.id_set = foc->config.angle_source == ANGLE_SOURCE_SENSORLESS ?
			foc->config.sensorless_align_current : 0.0f;
	foc->state.iq_set = 0.0f;
	enter_state(foc, MOTOR_STARTING);
}

static void enter_hfi_state(foc_t *foc, hfi_start_state_t state) {
	foc->manager.hfi_start_state = state;
	foc->manager.hfi_state_time = 0.0f;
}

static void enter_start_state(foc_t *foc, start_state_t state) {
	foc->manager.start_state = state;
	foc->manager.start_state_time = 0.0f;
}

static void finish_start(foc_t *foc) {
	foc->state.id_set = foc->manager.start_id_target;
	foc->state.iq_set = foc->manager.start_iq_target;
	foc->manager.start_state = START_SENSOR_READY;
	enter_state(foc, MOTOR_ENABLED);
}

static bool hall_sample_valid(const foc_t *foc, uint8_t *hall) {
	return read_hall_state(hall) && *hall < 8U &&
			foc->config.hall_table[*hall] >= 0 &&
			foc->config.hall_table[*hall] <= 5;
}

static void process_sensor_start(foc_t *foc, float dt) {
	bool valid = false;
	if (foc->config.angle_source == ANGLE_SOURCE_ENCODER) {
		if (foc->config.encoder_index_required &&
				!read_encoder_index_found()) {
			if (foc->manager.start_state != START_ENCODER_INDEX_SEARCH) {
				enter_start_state(foc, START_ENCODER_INDEX_SEARCH);
			}
			foc->manager.start_phase = normalize_phase(
					foc->manager.start_phase +
					foc->config.encoder_index_search_speed * dt);
			foc->manager.start_speed =
					foc->config.encoder_index_search_speed;
			foc->state.id_set = 0.0f;
			foc->state.iq_set = fminf(
					foc->config.encoder_index_search_current,
					foc->state.current_limit);
			if (foc->manager.state_time >=
					foc->config.encoder_index_search_timeout) {
				trigger_fault(foc, FAULT_ENCODER_INVALID);
			}
			return;
		}
		foc->state.encoder_index_found = true;
		valid = isfinite(read_position());
	} else {
		uint8_t hall = 0U;
		valid = hall_sample_valid(foc, &hall);
		if (valid && foc->manager.sensor_valid_samples > 0U &&
				hall != foc->manager.hall_state) {
			foc->manager.sensor_valid_samples = 0U;
		}
		if (valid) {
			foc->manager.hall_state = hall;
		}
	}
	if (valid) {
		if (foc->manager.sensor_valid_samples < UINT16_MAX) {
			foc->manager.sensor_valid_samples++;
		}
	} else {
		foc->manager.sensor_valid_samples = 0U;
	}
	if (foc->manager.sensor_valid_samples >=
			foc->config.sensor_start_samples) {
		finish_start(foc);
	} else if (foc->manager.state_time >= foc->config.sensor_start_timeout) {
		trigger_fault(foc, foc->config.angle_source == ANGLE_SOURCE_ENCODER ?
				FAULT_ENCODER_INVALID : FAULT_HALL_INVALID);
	}
}

static void process_sensorless_start(foc_t *foc, float dt) {
	motor_manager_t *manager = &foc->manager;
	const foc_config_t *config = &foc->config;
	manager->start_state_time += dt;
	if (manager->state_time >= config->sensorless_start_timeout) {
		trigger_fault(foc, FAULT_SENSORLESS_START);
		return;
	}

	switch (manager->start_state) {
	case START_ALIGN:
		foc->state.id_set = config->sensorless_align_current;
		foc->state.iq_set = 0.0f;
		manager->start_phase = 0.0f;
		manager->start_speed = 0.0f;
		if (manager->start_state_time >= config->sensorless_align_time) {
			foc->state.id_set = 0.0f;
			enter_start_state(foc, START_OPENLOOP_RAMP);
		}
		break;
	case START_OPENLOOP_RAMP: {
		float ramp = fminf(1.0f,
				manager->start_state_time / config->sensorless_ramp_time);
		manager->start_speed = manager->start_direction *
				config->sensorless_start_speed * ramp;
		manager->start_phase = normalize_phase(manager->start_phase +
				manager->start_speed * dt);
		foc->state.iq_set = manager->start_direction *
				fminf(config->sensorless_start_current,
				foc->state.current_limit);
		if (ramp >= 1.0f) {
			manager->observer_valid_time = 0.0f;
			enter_start_state(foc, START_OBSERVER_VALIDATE);
		}
		break;
	}
	case START_OBSERVER_VALIDATE: {
		manager->start_phase = normalize_phase(manager->start_phase +
				manager->start_speed * dt);
		float inductance = 0.5f * (config->motor_ld + config->motor_lq);
		float flux_alpha = foc->state.observer_flux_alpha -
				inductance * foc->state.i_alpha;
		float flux_beta = foc->state.observer_flux_beta -
				inductance * foc->state.i_beta;
		float flux = sqrtf(flux_alpha * flux_alpha + flux_beta * flux_beta);
		bool valid = flux >= config->motor_flux_linkage *
				config->observer_flux_min_ratio &&
				fabsf(phase_error(foc->state.observer_phase,
				manager->start_phase)) <= config->observer_phase_error_max;
		manager->observer_valid_time = valid ?
				manager->observer_valid_time + dt : 0.0f;
		if (manager->observer_valid_time >= config->observer_validate_time) {
			manager->observer_blend = 0.0f;
			enter_start_state(foc, START_OBSERVER_BLEND);
		}
		break;
	}
	case START_OBSERVER_BLEND:
		manager->start_phase = normalize_phase(manager->start_phase +
				manager->start_speed * dt);
		manager->observer_blend = fminf(1.0f,
				manager->start_state_time / config->observer_blend_time);
		if (manager->observer_blend >= 1.0f) {
			finish_start(foc);
		}
		break;
	default:
		trigger_fault(foc, FAULT_SENSORLESS_START);
		break;
	}
}

static float hfi_second_harmonic(const foc_t *foc) {
	float real = 0.0f;
	float imaginary = 0.0f;
	for (uint32_t index = 0U; index < foc->config.hfi_samples; ++index) {
		float angle = 2.0f * TWO_PI * (float)index /
				(float)foc->config.hfi_samples;
		real += foc->state.hfi_response[index] * cosf(angle);
		imaginary += foc->state.hfi_response[index] * sinf(angle);
	}
	return sqrtf(real * real + imaginary * imaginary) /
			(float)foc->config.hfi_samples;
}

static bool observer_flux_valid(const foc_t *foc) {
	float inductance = 0.5f * (foc->config.motor_ld + foc->config.motor_lq);
	float flux_alpha = foc->state.observer_flux_alpha -
			inductance * foc->state.i_alpha;
	float flux_beta = foc->state.observer_flux_beta -
			inductance * foc->state.i_beta;
	float flux = sqrtf(flux_alpha * flux_alpha + flux_beta * flux_beta);
	return isfinite(flux) && flux >= foc->config.motor_flux_linkage *
			foc->config.observer_flux_min_ratio;
}

static void reset_hfi_scan(foc_t *foc) {
	memset(foc->state.hfi_response, 0, sizeof(foc->state.hfi_response));
	foc->state.hfi_index = 0U;
	foc->state.hfi_cycles = 0U;
	foc->state.hfi_ready = false;
	foc->state.hfi_last_injection_valid = false;
	foc->state.hfi_last_injection_negative = false;
	foc->state.hfi_previous_current = 0.0f;
	foc->state.hfi_last_q_sign = 0.0f;
}

static void process_hfi_start(foc_t *foc, float dt) {
	motor_manager_t *manager = &foc->manager;
	const foc_config_t *config = &foc->config;
	manager->hfi_state_time += dt;
	if (manager->state_time >= config->hfi_start_timeout) {
		manager->hfi_start_state = HFI_START_FAILED;
		trigger_fault(foc, FAULT_HFI_NO_RESPONSE);
		return;
	}

	switch (manager->hfi_start_state) {
	case HFI_START_PRECHECK: {
		float bus_voltage = read_bus_voltage();
		float injection_modulation = isfinite(bus_voltage) && bus_voltage > 0.0f ?
				1.5f * config->hfi_voltage / bus_voltage : 2.0f;
		float maximum_modulation = 0.86602540378f * config->max_duty;
		if (!isfinite(bus_voltage) || bus_voltage < config->min_bus_voltage ||
				bus_voltage > config->max_bus_voltage ||
				fabsf(config->motor_ld - config->motor_lq) <
				config->hfi_min_saliency ||
				injection_modulation >= maximum_modulation) {
			manager->hfi_start_state = HFI_START_FAILED;
			trigger_fault(foc, FAULT_HFI_PRECHECK);
			break;
		}
		foc->state.bus_voltage = bus_voltage;
		foc->state.id_set = 0.0f;
		foc->state.iq_set = 0.0f;
		manager->hfi_valid_time = 0.0f;
		reset_hfi_scan(foc);
		enter_hfi_state(foc, HFI_START_SETTLE);
		break;
	}
	case HFI_START_SETTLE:
		if (foc->state.current_abs <= config->hfi_settle_current) {
			manager->hfi_valid_time += dt;
		} else {
			manager->hfi_valid_time = 0.0f;
		}
		if (manager->hfi_valid_time >= config->hfi_settle_time) {
			reset_hfi_scan(foc);
			enter_hfi_state(foc, HFI_START_SCAN);
		} else if (manager->hfi_state_time >= config->hfi_settle_timeout) {
			manager->hfi_start_state = HFI_START_FAILED;
			trigger_fault(foc, FAULT_HFI_SETTLE_TIMEOUT);
		}
		break;
	case HFI_START_SCAN:
		if (foc->state.hfi_ready) {
			enter_hfi_state(foc, HFI_START_RESOLVE_POLARITY);
		}
		break;
	case HFI_START_RESOLVE_POLARITY:
		if (!foc->state.hfi_ready || !isfinite(foc->state.hfi_angle) ||
				hfi_second_harmonic(foc) < config->hfi_response_min) {
			manager->hfi_start_state = HFI_START_FAILED;
			trigger_fault(foc, FAULT_HFI_NO_RESPONSE);
			break;
		}
		manager->hfi_valid_time = 0.0f;
		enter_hfi_state(foc, HFI_START_VALIDATE);
		break;
	case HFI_START_VALIDATE:
		if (foc->state.hfi_ready &&
				hfi_second_harmonic(foc) >= config->hfi_response_min) {
			manager->hfi_valid_time += dt;
		} else {
			manager->hfi_valid_time = 0.0f;
		}
		if (manager->hfi_valid_time >= config->hfi_validate_time) {
			manager->hfi_start_state = HFI_START_TRACK;
			manager->hfi_observer_blend = 0.0f;
			manager->hfi_switch_time = 0.0f;
			finish_start(foc);
		}
		break;
	default:
		manager->hfi_start_state = HFI_START_FAILED;
		trigger_fault(foc, FAULT_HFI_NO_RESPONSE);
		break;
	}
}

static void process_hfi_tracking(foc_t *foc, float dt) {
	motor_manager_t *manager = &foc->manager;
	const foc_config_t *config = &foc->config;
	float speed = fabsf(foc->state.observer_pll_speed);

	switch (manager->hfi_start_state) {
	case HFI_START_TRACK:
		manager->hfi_observer_blend = 0.0f;
		manager->hfi_switch_time = speed >= config->hfi_exit_speed ?
				manager->hfi_switch_time + dt : 0.0f;
		if (manager->hfi_switch_time >= config->hfi_exit_time &&
				observer_flux_valid(foc)) {
			manager->hfi_switch_time = 0.0f;
			enter_hfi_state(foc, HFI_START_BLEND_TO_OBSERVER);
		}
		break;
	case HFI_START_BLEND_TO_OBSERVER:
		if (!observer_flux_valid(foc)) {
			manager->hfi_observer_blend = 0.0f;
			enter_hfi_state(foc, HFI_START_TRACK);
			break;
		}
		manager->hfi_observer_blend = fminf(1.0f,
				manager->hfi_state_time / config->hfi_blend_time);
		if (manager->hfi_observer_blend >= 1.0f) {
			enter_hfi_state(foc, HFI_START_OBSERVER);
		}
		break;
	case HFI_START_OBSERVER:
		manager->hfi_observer_blend = 1.0f;
		manager->hfi_switch_time = speed <= config->hfi_enter_speed ?
				manager->hfi_switch_time + dt : 0.0f;
		if (manager->hfi_switch_time >= config->hfi_enter_time &&
				foc->state.hfi_ready) {
			manager->hfi_switch_time = 0.0f;
			enter_hfi_state(foc, HFI_START_BLEND_TO_HFI);
		}
		break;
	case HFI_START_BLEND_TO_HFI:
		if (!foc->state.hfi_ready) {
			manager->hfi_observer_blend = 1.0f;
			enter_hfi_state(foc, HFI_START_OBSERVER);
			break;
		}
		manager->hfi_observer_blend = fmaxf(0.0f, 1.0f -
				manager->hfi_state_time / config->hfi_blend_time);
		if (manager->hfi_observer_blend <= 0.0f) {
			enter_hfi_state(foc, HFI_START_TRACK);
		}
		break;
	default:
		break;
	}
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
		} else if ((events & MOTOR_EVENT_DETECT) != 0U) {
			begin_parameter_detection(foc);
		} else if ((events & MOTOR_EVENT_ENABLE) != 0U) {
			foc->run_state = RUN_STATE_RUNNING;
			begin_start(foc);
		} else {
			track_current_offsets(foc, dt);
		}
		break;
	case MOTOR_STARTING:
		if (foc->config.angle_source == ANGLE_SOURCE_ENCODER ||
				foc->config.angle_source == ANGLE_SOURCE_HALL) {
			process_sensor_start(foc, dt);
		} else if (foc->config.angle_source == ANGLE_SOURCE_SENSORLESS) {
			process_sensorless_start(foc, dt);
		} else if (foc->config.angle_source == ANGLE_SOURCE_HFI) {
			process_hfi_start(foc, dt);
		} else {
			finish_start(foc);
		}
		break;
	case MOTOR_ENABLED:
		foc->run_state = RUN_STATE_RUNNING;
		if (foc->config.angle_source == ANGLE_SOURCE_HFI) {
			foc->manager.hfi_state_time += dt;
			process_hfi_tracking(foc, dt);
		}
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
		process_parameter_detection(foc, dt,
				(events & MOTOR_EVENT_CANCEL) != 0U);
		break;
	case MOTOR_FAULT_LATCHED:
		foc->run_state = RUN_STATE_OFF;
		set_pwm_enabled(false);
		break;
	default:
		break;
	}
}
