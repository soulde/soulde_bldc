#include "soulde_foc/voltage_reconstruction.h"
#include "soulde_foc/platform_config.h"

#include <stddef.h>

#define ONE_BY_SQRT3 0.57735026919f
#define SQRT3_BY_2 0.86602540378f

static float signf_nonzero(float value) {
	return value < 0.0f ? -1.0f : 1.0f;
}

void reconstruct_phase_voltage(foc_t *foc, float dt) {
	if (foc == NULL || dt <= 0.0f) {
		return;
	}

	foc_state_data_t *state = &foc->state;
	float i_alpha_filter = state->phase_cos * state->id_filter -
			state->phase_sin * state->iq_filter;
	float i_beta_filter = state->phase_cos * state->iq_filter +
			state->phase_sin * state->id_filter;
	float ia_filter = i_alpha_filter;
	float ib_filter = -0.5f * i_alpha_filter + SQRT3_BY_2 * i_beta_filter;
	float ic_filter = -0.5f * i_alpha_filter - SQRT3_BY_2 * i_beta_filter;

	/* Estimate the voltage lost to deadtime from each phase-current direction. */
	float mod_alpha_sign = (2.0f * signf_nonzero(ia_filter) -
			signf_nonzero(ib_filter) - signf_nonzero(ic_filter)) / 3.0f;
	float mod_beta_sign = ONE_BY_SQRT3 * (signf_nonzero(ib_filter) -
			signf_nonzero(ic_filter));
	float compensation = PWM_DEADTIME_SECONDS / dt;
	state->mod_alpha_measured = state->mod_alpha -
			mod_alpha_sign * compensation;
	state->mod_beta_measured = state->mod_beta -
			mod_beta_sign * compensation;

	/* Reconstruct motor voltage only from PWM modulation and measured Vbus. */
	state->v_alpha = state->mod_alpha_measured *
			(2.0f / 3.0f) * state->bus_voltage;
	state->v_beta = state->mod_beta_measured *
			(2.0f / 3.0f) * state->bus_voltage;
}
