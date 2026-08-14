#include "soulde_foc/foc.h"
#include "soulde_foc/platform.h"
#include "soulde_foc/platform_config.h"

#include <math.h>
#include <stddef.h>

#define PI 3.14159265359f
#define TWO_PI 6.28318530718f

static float normalize_phase(float phase) {
	phase = fmodf(phase, TWO_PI);
	return phase < 0.0f ? phase + TWO_PI : phase;
}

static float blend_phase(float start, float observer, float blend) {
	float error = normalize_phase(observer - start);
	if (error > PI) {
		error -= TWO_PI;
	}
	return normalize_phase(start + error * blend);
}

current_pair_t select_current_pair(const uint32_t duty[3]) {
	/* Drop the phase with the smallest duty and sample the other two. */
	if (duty[0] <= duty[1] && duty[0] <= duty[2]) {
		return CURRENT_PAIR_BC;
	}
	if (duty[1] <= duty[0] && duty[1] <= duty[2]) {
		return CURRENT_PAIR_AC;
	}
	return CURRENT_PAIR_AB;
}

void track_current_offsets(foc_t *foc, float dt) {
	if (foc == NULL || dt <= 0.0f || !foc->initialized ||
			foc->manager.state != MOTOR_DISABLED ||
			foc->config.offset_tracking_rate <= 0.0f) {
		return;
	}

	motor_manager_t *manager = &foc->manager;
	if (!manager->offset_tracking_initialized) {
		manager->offset_tracking_pair = CURRENT_PAIR_AB;
		manager->offset_tracking_time = 0.0f;
		manager->offset_tracking_initialized = true;
		foc->state.current_pair = CURRENT_PAIR_AB;
		configure_current_sample_pair(CURRENT_PAIR_AB);
		return;
	}

	manager->offset_tracking_time += dt;
	if (manager->offset_tracking_time < foc->config.offset_tracking_interval) {
		return;
	}

	float raw[2];
	if (!read_current_samples_raw(raw) || !isfinite(raw[0]) ||
			!isfinite(raw[1])) {
		manager->offset_tracking_time = 0.0f;
		return;
	}

	float *offset_adc1;
	float *offset_adc2;
	if (manager->offset_tracking_pair == CURRENT_PAIR_AB) {
		offset_adc1 = &foc->state.current_offsets.adc1_a;
		offset_adc2 = &foc->state.current_offsets.adc2_b;
	} else {
		offset_adc1 = &foc->state.current_offsets.adc1_b;
		offset_adc2 = &foc->state.current_offsets.adc2_c;
	}
	if (fabsf(raw[0] - *offset_adc1) <=
			foc->config.offset_tracking_max_error &&
			fabsf(raw[1] - *offset_adc2) <=
			foc->config.offset_tracking_max_error) {
		float alpha = fminf(1.0f, foc->config.offset_tracking_rate *
				manager->offset_tracking_time);
		*offset_adc1 += alpha * (raw[0] - *offset_adc1);
		*offset_adc2 += alpha * (raw[1] - *offset_adc2);
	}

	manager->offset_tracking_pair = manager->offset_tracking_pair ==
			CURRENT_PAIR_AB ? CURRENT_PAIR_BC : CURRENT_PAIR_AB;
	manager->offset_tracking_time = 0.0f;
	foc->state.current_pair = manager->offset_tracking_pair;
	configure_current_sample_pair(manager->offset_tracking_pair);
}

bool convert_current_samples(const current_offsets_t *offsets,
		current_pair_t pair, const float raw[2], float current[3]) {
	if (offsets == NULL || raw == NULL || current == NULL) {
		return false;
	}

	switch (pair) {
	case CURRENT_PAIR_AB:
		current[0] = (raw[0] - offsets->adc1_a) * CURRENT_SCALE;
		current[1] = (raw[1] - offsets->adc2_b) * CURRENT_SCALE;
		current[2] = -(current[0] + current[1]);
		break;
	case CURRENT_PAIR_AC:
		current[0] = (raw[0] - offsets->adc1_a) * CURRENT_SCALE;
		current[2] = (raw[1] - offsets->adc2_c) * CURRENT_SCALE;
		current[1] = -(current[0] + current[2]);
		break;
	case CURRENT_PAIR_BC:
		current[1] = (raw[0] - offsets->adc1_b) * CURRENT_SCALE;
		current[2] = (raw[1] - offsets->adc2_c) * CURRENT_SCALE;
		current[0] = -(current[1] + current[2]);
		break;
	default:
		return false;
	}
	return true;
}

void current_sample_isr(foc_t *foc, float dt) {
	float raw[2];
	if (foc == NULL || dt <= 0.0f || foc->run_state != RUN_STATE_RUNNING ||
			!read_current_samples_raw(raw) ||
			!convert_current_samples(&foc->state.current_offsets,
					foc->state.current_pair,
					raw, foc->state.phase_current)) {
		return;
	}

	clarke_transform(foc->state.phase_current[0], foc->state.phase_current[1],
			&foc->state.i_alpha, &foc->state.i_beta);
	foc->state.bus_voltage = read_bus_voltage();
	if (!check_protection(foc)) {
		return;
	}
	bool checking_sensor = foc->manager.state == MOTOR_STARTING &&
			(foc->config.angle_source == ANGLE_SOURCE_ENCODER ||
			foc->config.angle_source == ANGLE_SOURCE_HALL);
	if (!checking_sensor && foc->control_mode != CONTROL_MODE_HANDBRAKE &&
			foc->control_mode != CONTROL_MODE_OPENLOOP &&
			foc->control_mode != CONTROL_MODE_OPENLOOP_PHASE) {
		if (!update_rotor_estimation(foc, dt)) {
			trigger_fault(foc, FAULT_INVALID_MEASUREMENT);
			return;
		}
	}
	bool starting_sensorless = foc->manager.state == MOTOR_STARTING &&
			foc->config.angle_source == ANGLE_SOURCE_SENSORLESS;
	if (starting_sensorless) {
		foc->state.phase = foc->manager.start_state == START_OBSERVER_BLEND ?
				blend_phase(foc->manager.start_phase,
				foc->state.observer_phase, foc->manager.observer_blend) :
				foc->manager.start_phase;
		foc->state.electrical_speed = foc->manager.start_speed;
	} else if (foc->manager.state != MOTOR_STARTING) {
		update_outer_control(foc, dt);
	}
	if (foc->fault != FAULT_NONE) {
		return;
	}
	foc->state.phase_sin = sinf(foc->state.phase);
	foc->state.phase_cos = cosf(foc->state.phase);

	if (foc->control_mode == CONTROL_MODE_BRAKE) {
		foc->state.iq_set = -copysignf(fabsf(foc->state.iq_set),
				foc->state.electrical_speed);
	}
	if (foc->config.angle_source == ANGLE_SOURCE_HFI &&
			!foc->state.hfi_ready) {
		foc->state.iq_set = 0.0f;
	}
	update_current_reference(foc, dt);
	limit_current_targets(foc);
	control_current(foc, dt);
	apply_hfi_injection(foc);
	reconstruct_phase_voltage(foc, dt);
	if (foc->fault != FAULT_NONE) {
		return;
	}
	write_pwm_duty(foc->state.duty, PWM_PERIOD_TICKS);
	set_pwm_enabled(true);

	/* Configure the ADC channels for the next synchronized V0 sample. */
	foc->state.current_pair = select_current_pair(foc->state.duty);
	configure_current_sample_pair(foc->state.current_pair);
}
