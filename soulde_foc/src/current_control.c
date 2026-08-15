#include "soulde_foc/foc.h"
#include "internal.h"

#include <math.h>
#include <stddef.h>

#define ONE_BY_SQRT3 0.57735026919f
#define TWO_BY_SQRT3 1.15470053838f

void limit_current_targets(foc_t *foc) {
	if (foc == NULL) {
		return;
	}
	float id = clamp_absf(foc->state.id_set, foc->state.current_limit);
	float iq_max = sqrtf(fmaxf(0.0f, squaref(foc->state.current_limit) -
			squaref(id)));
	foc->state.id_set = id;
	foc->state.iq_set = clamp_absf(foc->state.iq_set, iq_max);
}

void control_current(foc_t *foc, float dt) {
	if (foc == NULL || dt <= 0.0f) {
		return;
	}
	foc_state_data_t *state = &foc->state;
	const foc_config_t *config = &foc->config;
	park_transform(state->i_alpha, state->i_beta, state->phase_sin,
			state->phase_cos, &state->id, &state->iq);
	float filter = config->current_filter_const;
	state->id_filter += filter * (state->id - state->id_filter);
	state->iq_filter += filter * (state->iq - state->iq_filter);

	float error_d = state->id_set - state->id;
	float error_q = state->iq_set - state->iq;
	state->vd_int += error_d * config->current_ki * dt;
	state->vq_int += error_q * config->current_ki * dt;
	state->vd = state->vd_int + error_d * config->current_kp;
	state->vq = state->vq_int + error_q * config->current_kp;

	bool use_decoupling = foc->control_mode == CONTROL_MODE_CURRENT ||
			foc->control_mode == CONTROL_MODE_BRAKE ||
			foc->control_mode == CONTROL_MODE_SPEED ||
			foc->control_mode == CONTROL_MODE_POSITION ||
			foc->control_mode == CONTROL_MODE_MIT;
	if (use_decoupling && (config->decoupling_mode == DECOUPLING_CROSS ||
				config->decoupling_mode == DECOUPLING_CROSS_BEMF)) {
		state->vd -= state->iq * state->electrical_speed * config->motor_lq;
		state->vq += state->id * state->electrical_speed * config->motor_ld;
	}
	if (use_decoupling && (config->decoupling_mode == DECOUPLING_BEMF ||
				config->decoupling_mode == DECOUPLING_CROSS_BEMF)) {
		state->vq += state->electrical_speed * config->motor_flux_linkage;
	}

	float bus_voltage = fmaxf(state->bus_voltage, config->min_bus_voltage);
	float max_v_mag = ONE_BY_SQRT3 * config->max_duty * bus_voltage *
			config->overmod_factor;
	float max_vd = max_v_mag * config->vd_max_fraction;
	state->vd = clamp_absf(state->vd, max_vd);
	state->vd_int = clamp_absf(state->vd_int, max_vd);
	float max_vq = sqrtf(fmaxf(0.0f, squaref(max_v_mag) -
			squaref(state->vd)));
	state->vq = clamp_absf(state->vq, max_vq);
	state->vq_int = clamp_absf(state->vq_int, max_vq);

	float voltage_normalize = 1.5f / bus_voltage;
	state->mod_d = state->vd * voltage_normalize;
	state->mod_q = state->vq * voltage_normalize;
	state->mod_q_filter += 0.2f * (state->mod_q - state->mod_q_filter);
	state->mod_q_filter = clamp_absf(state->mod_q_filter, 1.0f);
	float duty_now = copysignf(hypotf(state->mod_d, state->mod_q) *
			TWO_BY_SQRT3 / config->overmod_factor, state->vq);
	state->duty_abs_filtered += 0.01f *
			(fabsf(duty_now) - state->duty_abs_filtered);
	state->duty_abs_filtered = fminf(state->duty_abs_filtered, 1.0f);
	inverse_park_transform(state->mod_d, state->mod_q, state->phase_sin,
			state->phase_cos, &state->mod_alpha, &state->mod_beta);
	state->current_abs = sqrtf(squaref(state->id) +
			squaref(state->iq));
	space_vector_modulation(state->mod_alpha, state->mod_beta, config->max_duty,
			PWM_PERIOD_TICKS, state->duty, &state->svm_sector);
}
