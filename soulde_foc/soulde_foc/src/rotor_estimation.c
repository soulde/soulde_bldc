#include "soulde_foc/rotor_estimation.h"
#include "soulde_foc/encoder.h"
#include "soulde_foc/modulation.h"
#include "soulde_foc/platform.h"
#include "soulde_foc/platform_config.h"
#include "soulde_foc/protection.h"

#include <math.h>
#include <stddef.h>

#define PI 3.14159265359f
#define TWO_PI 6.28318530718f
#define SQRT3_BY_2 0.86602540378f

static float normalize_phase(float phase) {
	phase = fmodf(phase, TWO_PI);
	return phase < 0.0f ? phase + TWO_PI : phase;
}

static float phase_error(float target, float phase) {
	float error = normalize_phase(target - phase);
	return error > PI ? error - TWO_PI : error;
}

static float blend_phase(float sensor, float observer, float blend) {
	return normalize_phase(sensor + phase_error(observer, sensor) * blend);
}

static void update_observer(foc_t *foc, float dt) {
	foc_state_data_t *state = &foc->state;
	const foc_config_t *config = &foc->config;
	float inductance = config->motor_ld;
	float current_square = state->id * state->id + state->iq * state->iq;
	if (current_square > 0.01f) {
		inductance += (config->motor_lq - config->motor_ld) *
				state->iq * state->iq / current_square;
	}
	float lambda = state->observer_lambda;
	float l_ia = inductance * state->i_alpha;
	float l_ib = inductance * state->i_beta;
	float r_ia = config->motor_resistance * state->i_alpha;
	float r_ib = config->motor_resistance * state->i_beta;
	float gamma_half = 0.5f * config->observer_gain;
	float error;
	switch (config->observer_type) {
	case OBSERVER_ORTEGA_ORIGINAL:
		error = lambda * lambda -
				(state->observer_flux_alpha - l_ia) *
				(state->observer_flux_alpha - l_ia) -
				(state->observer_flux_beta - l_ib) *
				(state->observer_flux_beta - l_ib);
		error = fminf(error, 0.0f);
		state->observer_flux_alpha += (state->v_alpha - r_ia + gamma_half *
				(state->observer_flux_alpha - l_ia) * error) * dt;
		state->observer_flux_beta += (state->v_beta - r_ib + gamma_half *
				(state->observer_flux_beta - l_ib) * error) * dt;
		break;
	case OBSERVER_MXLEMMING:
	case OBSERVER_MXLEMMING_LAMBDA_COMP:
		/* MXLEMMING observer by David Molony, ported from VESC foc_math.c. */
		state->observer_flux_alpha += (state->v_alpha - r_ia) * dt - inductance *
				(state->i_alpha - state->observer_i_alpha_previous);
		state->observer_flux_beta += (state->v_beta - r_ib) * dt - inductance *
				(state->i_beta - state->observer_i_beta_previous);
		if (config->observer_type == OBSERVER_MXLEMMING_LAMBDA_COMP) {
			error = state->observer_lambda * state->observer_lambda -
					state->observer_flux_alpha * state->observer_flux_alpha -
					state->observer_flux_beta * state->observer_flux_beta;
			state->observer_lambda += 0.1f * gamma_half *
					state->observer_lambda * -error * dt;
			state->observer_lambda = fmaxf(config->motor_flux_linkage * 0.3f,
					fminf(state->observer_lambda,
					config->motor_flux_linkage * 2.5f));
			lambda = state->observer_lambda;
		} else {
			lambda = config->motor_flux_linkage;
		}
		state->observer_flux_alpha = fmaxf(-lambda,
				fminf(state->observer_flux_alpha, lambda));
		state->observer_flux_beta = fmaxf(-lambda,
				fminf(state->observer_flux_beta, lambda));
		l_ia = 0.0f;
		l_ib = 0.0f;
		break;
	case OBSERVER_ORTEGA_LAMBDA_COMP:
		error = state->observer_lambda * state->observer_lambda -
				(state->observer_flux_alpha - l_ia) *
				(state->observer_flux_alpha - l_ia) -
				(state->observer_flux_beta - l_ib) *
				(state->observer_flux_beta - l_ib);
		state->observer_lambda += 0.2f * gamma_half *
				state->observer_lambda * -error * dt;
		state->observer_lambda = fmaxf(config->motor_flux_linkage * 0.3f,
				fminf(state->observer_lambda,
				config->motor_flux_linkage * 2.5f));
		error = fminf(error, 0.0f);
		state->observer_flux_alpha += (state->v_alpha - r_ia + gamma_half *
				(state->observer_flux_alpha - l_ia) * error) * dt;
		state->observer_flux_beta += (state->v_beta - r_ib + gamma_half *
				(state->observer_flux_beta - l_ib) * error) * dt;
		break;
	case OBSERVER_MXV:
	case OBSERVER_MXV_LAMBDA_COMP:
	case OBSERVER_MXV_LAMBDA_COMP_LIN:
		state->observer_flux_alpha += (state->v_alpha - r_ia) * dt;
		state->observer_flux_beta += (state->v_beta - r_ib) * dt;
		float magnitude = hypotf(state->observer_flux_alpha - l_ia,
				state->observer_flux_beta - l_ib);
		if (config->observer_type == OBSERVER_MXV_LAMBDA_COMP_LIN) {
			float factor = 0.1f * gamma_half * dt *
					state->observer_lambda * state->observer_lambda;
			state->observer_lambda += factor *
					(magnitude - state->observer_lambda);
		} else if (config->observer_type == OBSERVER_MXV_LAMBDA_COMP) {
			error = state->observer_lambda * state->observer_lambda -
					magnitude * magnitude;
			state->observer_lambda += 0.2f * gamma_half *
					state->observer_lambda * -error * dt;
		}
		if (config->observer_type != OBSERVER_MXV) {
			state->observer_lambda = fmaxf(config->motor_flux_linkage * 0.3f,
					fminf(state->observer_lambda,
					config->motor_flux_linkage * 2.5f));
			lambda = state->observer_lambda;
		} else {
			lambda = config->motor_flux_linkage;
		}
		if (magnitude > lambda) {
			state->observer_flux_alpha =
					state->observer_flux_alpha / magnitude * lambda;
			state->observer_flux_beta =
					state->observer_flux_beta / magnitude * lambda;
		}
		break;
	default:
		break;
	}
	state->observer_i_alpha_previous = state->i_alpha;
	state->observer_i_beta_previous = state->i_beta;
	if (!isfinite(state->observer_flux_alpha)) {
		state->observer_flux_alpha = 0.0f;
	}
	if (!isfinite(state->observer_flux_beta)) {
		state->observer_flux_beta = 0.0f;
	}
	float magnitude = hypotf(state->observer_flux_alpha,
			state->observer_flux_beta);
	if (magnitude < config->motor_flux_linkage * 0.5f) {
		state->observer_flux_alpha *= 1.1f;
		state->observer_flux_beta *= 1.1f;
	}
	state->observer_phase = normalize_phase(atan2f(
			state->observer_flux_beta - l_ib,
			state->observer_flux_alpha - l_ia));
}

static void run_pll(foc_t *foc, float phase, float dt) {
	foc_state_data_t *state = &foc->state;
	float error = phase_error(phase, state->observer_pll_phase);
	state->observer_pll_phase = normalize_phase(state->observer_pll_phase +
			(state->observer_pll_speed + foc->config.observer_pll_kp * error) * dt);
	state->observer_pll_speed += foc->config.observer_pll_ki * error * dt;
}

static bool observer_signal_valid(const foc_t *foc) {
	float magnitude = hypotf(foc->state.observer_flux_alpha,
			foc->state.observer_flux_beta);
	return isfinite(magnitude) && magnitude >= foc->config.motor_flux_linkage *
			foc->config.observer_flux_min_ratio;
}

static void validate_sensor_observer(foc_t *foc, float sensor_phase, float dt) {
	bool valid = observer_signal_valid(foc) &&
			fabsf(phase_error(foc->state.observer_phase, sensor_phase)) <=
			foc->config.sensor_observer_max_phase_error;
	foc->state.sensor_observer_valid_time = valid ?
			foc->state.sensor_observer_valid_time + dt : 0.0f;
	if (foc->state.sensor_observer_valid_time >=
			foc->config.sensor_observer_validation_time) {
		foc->state.sensor_observer_ready = true;
	}
}

static bool update_encoder_phase(foc_t *foc, float dt, float *phase) {
	float mechanical = read_position();
	bool index_found = !foc->config.encoder_index_required ||
			read_encoder_index_found();
	foc->state.encoder_index_found = index_found;
	if (!isfinite(mechanical) || !index_found) {
		foc->state.mechanical_position_valid = false;
		foc->state.sensor_invalid_time += dt;
		if (foc->state.sensor_observer_ready && observer_signal_valid(foc)) {
			foc->state.sensor_observer_active = true;
			*phase = foc->state.observer_phase;
			return true;
		}
		if (foc->state.sensor_invalid_time >= foc->config.encoder_loss_timeout) {
			trigger_fault(foc, FAULT_ENCODER_INVALID);
			return false;
		}
		*phase = foc->state.sensor_phase;
		return true;
	}

	foc->state.sensor_invalid_time = 0.0f;
	mechanical = correct_encoder_position(
			&foc->config.dual_encoder.encoder_a, mechanical);
	foc->state.position = mechanical;
	foc->state.mechanical_position_valid = true;
	if (foc->config.encoder_inverted) {
		mechanical = -mechanical;
	}
	foc->state.sensor_phase = normalize_phase(mechanical *
			(float)foc->config.motor_pole_pairs +
			foc->config.encoder_electrical_offset);
	validate_sensor_observer(foc, foc->state.sensor_phase, dt);
	foc->state.sensor_observer_active = false;
	*phase = blend_phase(foc->state.sensor_phase, foc->state.observer_phase,
			fminf(1.0f, fabsf(foc->state.observer_pll_speed) /
			foc->config.sensorless_transition_speed));
	return true;
}

static int hall_step(int current, int previous) {
	int difference = current - previous;
	if (difference > 3) {
		difference -= 6;
	} else if (difference < -3) {
		difference += 6;
	}
	return difference;
}

static bool update_hall_phase(foc_t *foc, float dt, float *phase) {
	foc_state_data_t *state = &foc->state;
	state->hall_edge_time += dt;
	uint8_t hall = 0U;
	bool sample_valid = read_hall_state(&hall) && hall < 8U &&
			foc->config.hall_table[hall] >= 0 &&
			foc->config.hall_table[hall] <= 5;
	if (sample_valid) {
		int sector = foc->config.hall_table[hall];
		float center = (float)sector * PI / 3.0f;
		if (state->hall_previous_sector < 0) {
			state->hall_previous_sector = (int8_t)sector;
			state->hall_phase = center;
			state->hall_edge_interval = 0.0f;
			state->hall_edge_time = 0.0f;
		} else if (sector != state->hall_previous_sector) {
			int step = hall_step(sector, state->hall_previous_sector);
			if (step == 1 || step == -1) {
				state->hall_edge_interval = copysignf(state->hall_edge_time,
						(float)step);
				state->hall_edge_time = 0.0f;
				state->hall_phase = normalize_phase(center -
						(float)step * PI / 6.0f);
				state->hall_previous_sector = (int8_t)sector;
				state->hall_invalid_transitions = 0U;
			} else if (state->hall_invalid_transitions < UINT16_MAX) {
				state->hall_invalid_transitions++;
			}
		}
		state->sensor_phase = center;
	}

	if (sample_valid) {
		state->sensor_invalid_time = 0.0f;
	} else {
		state->sensor_invalid_time += dt;
	}
	bool transition_lost = fabsf(state->observer_pll_speed) >=
			foc->config.hall_interpolation_speed &&
			state->hall_edge_time >= foc->config.hall_transition_timeout;
	bool failed = (!sample_valid && state->sensor_invalid_time >=
			foc->config.hall_transition_timeout) || transition_lost ||
			state->hall_invalid_transitions >=
			foc->config.hall_invalid_transition_limit;
	if (failed) {
		if (state->sensor_observer_ready && observer_signal_valid(foc)) {
			state->sensor_observer_active = true;
			*phase = state->observer_phase;
			return true;
		}
		trigger_fault(foc, FAULT_HALL_INVALID);
		return false;
	}
	if (!sample_valid) {
		bool takeover = state->sensor_observer_ready &&
				observer_signal_valid(foc);
		*phase = takeover ? state->observer_phase : state->hall_phase;
		state->sensor_observer_active = takeover;
		return true;
	}

	float speed = state->hall_edge_interval != 0.0f ?
			(PI / 3.0f) / state->hall_edge_interval : 0.0f;
	if (fabsf(speed) < foc->config.hall_interpolation_speed) {
		state->hall_phase = state->sensor_phase;
	} else {
		float error = phase_error(state->sensor_phase, state->hall_phase);
		if (fabsf(error) < PI / 6.0f ||
				copysignf(1.0f, error) != copysignf(1.0f, speed)) {
			state->hall_phase = normalize_phase(state->hall_phase + speed * dt);
		} else {
			state->hall_phase = normalize_phase(state->hall_phase + error * 0.01f);
		}
	}
	validate_sensor_observer(foc, state->hall_phase, dt);
	state->sensor_observer_active = false;
	*phase = blend_phase(state->hall_phase, state->observer_phase,
			fminf(1.0f, fabsf(state->observer_pll_speed) /
			foc->config.sensorless_transition_speed));
	return true;
}

static void finish_hfi_scan(foc_t *foc) {
	foc_state_data_t *state = &foc->state;
	float real1 = 0.0f;
	float imag1 = 0.0f;
	float real2 = 0.0f;
	float imag2 = 0.0f;
	for (uint32_t index = 0U; index < foc->config.hfi_samples; ++index) {
		float angle = TWO_PI * (float)index / (float)foc->config.hfi_samples;
		float response = state->hfi_response[index];
		real1 += response * cosf(angle);
		imag1 += response * sinf(angle);
		real2 += response * cosf(2.0f * angle);
		imag2 += response * sinf(2.0f * angle);
	}
	float angle = normalize_phase(-0.5f * atan2f(imag2, real2));
	if (foc->config.hfi_ambiguity == HFI_AMBIGUITY_SIX_VECTOR) {
		float polarity = normalize_phase(-atan2f(imag1, real1));
		if (fabsf(phase_error(polarity, angle)) > (PI * 0.5f)) {
			angle = normalize_phase(angle + PI);
		}
	} else {
		uint32_t axis = (uint32_t)(angle * (float)foc->config.hfi_samples /
				TWO_PI) % foc->config.hfi_samples;
		uint32_t opposite = (axis + foc->config.hfi_samples / 2U) %
				foc->config.hfi_samples;
		float positive = state->hfi_response[axis];
		float negative = state->hfi_response[opposite];
		if (foc->config.hfi_ambiguity == HFI_AMBIGUITY_D_DOUBLE_PULSE) {
			uint32_t next = (axis + 1U) % foc->config.hfi_samples;
			uint32_t opposite_next = (opposite + 1U) % foc->config.hfi_samples;
			positive = 0.5f * (positive + state->hfi_response[next]);
			negative = 0.5f * (negative + state->hfi_response[opposite_next]);
		}
		if (negative > positive) {
			angle = normalize_phase(angle + PI);
		}
	}
	if (state->hfi_cycles > 0U &&
			fabsf(phase_error(angle + PI, state->hfi_angle)) <
			fabsf(phase_error(angle, state->hfi_angle))) {
		angle = normalize_phase(angle + PI);
	}
	state->hfi_angle = angle;
	if (state->hfi_cycles < UINT16_MAX) {
		state->hfi_cycles++;
	}
	state->hfi_ready = state->hfi_cycles >= foc->config.hfi_start_cycles;
}

static void process_hfi_response(foc_t *foc, float dt) {
	foc_state_data_t *state = &foc->state;
	if (!state->hfi_last_injection_valid) {
		return;
	}
	float sample_angle = state->hfi_injection_angle;
	if (state->hfi_ready && foc->config.hfi_mode == HFI_MODE_V5) {
		sample_angle += PI * 0.5f;
	}
	float projection = cosf(sample_angle) * state->i_alpha +
			sinf(sample_angle) * state->i_beta;
	if (!state->hfi_last_injection_negative) {
		state->hfi_previous_current = projection;
	} else {
		if (state->hfi_ready) {
			float response = (state->hfi_previous_current - projection) /
					(2.0f * foc->config.hfi_voltage * dt);
			float inv_ld = 1.0f / foc->config.motor_ld;
			float inv_lq = 1.0f / foc->config.motor_lq;
			float error;
			if (foc->config.hfi_mode == HFI_MODE_V5) {
				error = response / (inv_lq - inv_ld);
			} else {
				error = state->hfi_last_q_sign *
						(response / (2.0f * 0.5f * (inv_ld + inv_lq)) - 1.0f);
			}
			error = fmaxf(-foc->config.hfi_max_error,
					fminf(error, foc->config.hfi_max_error));
			state->hfi_angle = normalize_phase(state->hfi_angle -
					foc->config.hfi_gain * error);
			return;
		}
		state->hfi_response[state->hfi_index] =
				state->hfi_previous_current - projection;
		state->hfi_index++;
		if (state->hfi_index >= foc->config.hfi_samples) {
			state->hfi_index = 0U;
			finish_hfi_scan(foc);
		}
	}
}

bool update_rotor_estimation(foc_t *foc, float dt) {
	if (foc == NULL || dt <= 0.0f) {
		return false;
	}
	if (foc->config.angle_source == ANGLE_SOURCE_EXTERNAL) {
		foc->state.phase = normalize_phase(read_electrical_phase());
		foc->state.electrical_speed = read_electrical_speed();
		return isfinite(foc->state.phase) &&
				isfinite(foc->state.electrical_speed);
	}

	update_observer(foc, dt);
	process_hfi_response(foc, dt);
	float selected_phase = foc->state.observer_phase;
	switch (foc->config.angle_source) {
	case ANGLE_SOURCE_ENCODER:
		if (!update_encoder_phase(foc, dt, &selected_phase)) {
			return false;
		}
		break;
	case ANGLE_SOURCE_HALL:
		if (!update_hall_phase(foc, dt, &selected_phase)) {
			return false;
		}
		break;
	case ANGLE_SOURCE_HFI:
		if (foc->state.hfi_ready &&
				foc->manager.hfi_observer_blend < 1.0f) {
			selected_phase = blend_phase(foc->state.hfi_angle,
					foc->state.observer_phase,
					foc->manager.hfi_observer_blend);
		}
		break;
	case ANGLE_SOURCE_SENSORLESS:
	default:
		break;
	}
	run_pll(foc, selected_phase, dt);
	foc->state.phase = selected_phase;
	foc->state.electrical_speed = foc->state.observer_pll_speed;
	return isfinite(foc->state.phase) && isfinite(foc->state.electrical_speed);
}

void apply_hfi_injection(foc_t *foc) {
	bool startup_injection = foc != NULL &&
			foc->manager.state == MOTOR_STARTING &&
			(foc->manager.hfi_start_state == HFI_START_SCAN ||
			foc->manager.hfi_start_state == HFI_START_VALIDATE);
	bool tracking_injection = foc != NULL &&
			foc->manager.state == MOTOR_ENABLED &&
			(foc->manager.hfi_start_state == HFI_START_TRACK ||
			foc->manager.hfi_start_state == HFI_START_BLEND_TO_OBSERVER ||
			foc->manager.hfi_start_state == HFI_START_BLEND_TO_HFI);
	if (foc == NULL || foc->config.angle_source != ANGLE_SOURCE_HFI ||
			(!startup_injection && !tracking_injection) ||
			foc->control_mode == CONTROL_MODE_HANDBRAKE ||
			foc->control_mode == CONTROL_MODE_OPENLOOP ||
			foc->control_mode == CONTROL_MODE_OPENLOOP_PHASE ||
			fabsf(foc->state.observer_pll_speed) >=
			foc->config.hfi_max_electrical_speed) {
		if (foc != NULL) {
			foc->state.hfi_last_injection_valid = false;
		}
		return;
	}
	float angle;
	if (!foc->state.hfi_ready) {
		angle = TWO_PI * (float)foc->state.hfi_index /
				(float)foc->config.hfi_samples;
	} else if (foc->config.hfi_mode == HFI_MODE_V5) {
		angle = foc->state.hfi_angle;
	} else {
		if (fabsf(foc->state.iq_set) > foc->config.hfi_current_hysteresis) {
			foc->state.hfi_last_q_sign = foc->state.iq_set < 0.0f ? -1.0f : 1.0f;
		}
		if (foc->state.hfi_last_q_sign == 0.0f) {
			foc->state.hfi_last_q_sign = 1.0f;
		}
		angle = foc->state.hfi_angle +
				foc->state.hfi_last_q_sign * PI * 0.25f;
	}
	bool negative = foc->state.hfi_last_injection_valid ?
			!foc->state.hfi_last_injection_negative : false;
	float sign = negative ? -1.0f : 1.0f;
	float modulation = 1.5f * foc->config.hfi_voltage /
			foc->state.bus_voltage;
	foc->state.mod_alpha += sign * modulation * cosf(angle);
	foc->state.mod_beta += sign * modulation * sinf(angle);
	float magnitude = sqrtf(foc->state.mod_alpha * foc->state.mod_alpha +
			foc->state.mod_beta * foc->state.mod_beta);
	float maximum = SQRT3_BY_2 * foc->config.max_duty;
	if (magnitude > maximum) {
		foc->state.mod_alpha *= maximum / magnitude;
		foc->state.mod_beta *= maximum / magnitude;
	}
	space_vector_modulation(foc->state.mod_alpha, foc->state.mod_beta,
			foc->config.max_duty, PWM_PERIOD_TICKS, foc->state.duty,
			&foc->state.svm_sector);
	foc->state.hfi_injection_angle = angle;
	foc->state.hfi_last_injection_negative = negative;
	foc->state.hfi_last_injection_valid = true;
}
