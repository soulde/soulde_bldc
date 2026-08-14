#include "soulde_foc/modulation.h"

#include <stddef.h>

#define ONE_BY_SQRT3 0.57735026919f
#define TWO_BY_SQRT3 1.15470053838f

static int clamp_int(int value, int minimum, int maximum) {
	if (value < minimum) {
		return minimum;
	}
	if (value > maximum) {
		return maximum;
	}
	return value;
}

void space_vector_modulation(float alpha, float beta, float max_mod,
		uint32_t period, uint32_t duty[3], uint8_t *sector_out) {
	if (duty == NULL || period == 0U) {
		return;
	}

	uint8_t sector;
	if (beta >= 0.0f) {
		if (alpha >= 0.0f) {
			sector = ONE_BY_SQRT3 * beta > alpha ? 2U : 1U;
		} else {
			sector = -ONE_BY_SQRT3 * beta > alpha ? 3U : 2U;
		}
	} else if (alpha >= 0.0f) {
		sector = -ONE_BY_SQRT3 * beta > alpha ? 5U : 6U;
	} else {
		sector = ONE_BY_SQRT3 * beta > alpha ? 4U : 5U;
	}

	int t_a = 0;
	int t_b = 0;
	int t_c = 0;
	float period_f = (float)period;
	switch (sector) {
	case 1: {
		int t1 = (int)((alpha - ONE_BY_SQRT3 * beta) * period_f);
		int t2 = (int)(TWO_BY_SQRT3 * beta * period_f);
		t_a = ((int)period + t1 + t2) / 2;
		t_b = t_a - t1;
		t_c = t_b - t2;
	} break;
	case 2: {
		int t2 = (int)((alpha + ONE_BY_SQRT3 * beta) * period_f);
		int t3 = (int)((-alpha + ONE_BY_SQRT3 * beta) * period_f);
		t_b = ((int)period + t2 + t3) / 2;
		t_a = t_b - t3;
		t_c = t_a - t2;
	} break;
	case 3: {
		int t3 = (int)(TWO_BY_SQRT3 * beta * period_f);
		int t4 = (int)((-alpha - ONE_BY_SQRT3 * beta) * period_f);
		t_b = ((int)period + t3 + t4) / 2;
		t_c = t_b - t3;
		t_a = t_c - t4;
	} break;
	case 4: {
		int t4 = (int)((-alpha + ONE_BY_SQRT3 * beta) * period_f);
		int t5 = (int)(-TWO_BY_SQRT3 * beta * period_f);
		t_c = ((int)period + t4 + t5) / 2;
		t_b = t_c - t5;
		t_a = t_b - t4;
	} break;
	case 5: {
		int t5 = (int)((-alpha - ONE_BY_SQRT3 * beta) * period_f);
		int t6 = (int)((alpha - ONE_BY_SQRT3 * beta) * period_f);
		t_c = ((int)period + t5 + t6) / 2;
		t_a = t_c - t5;
		t_b = t_a - t6;
	} break;
	case 6: {
		int t6 = (int)(-TWO_BY_SQRT3 * beta * period_f);
		int t1 = (int)((alpha + ONE_BY_SQRT3 * beta) * period_f);
		t_a = ((int)period + t6 + t1) / 2;
		t_c = t_a - t1;
		t_b = t_c - t6;
	} break;
	default:
		break;
	}

	int t_max = (int)(period_f * (1.0f - (1.0f - max_mod) * 0.5f));
	t_max = clamp_int(t_max, 0, (int)period);
	duty[0] = (uint32_t)clamp_int(t_a, 0, t_max);
	duty[1] = (uint32_t)clamp_int(t_b, 0, t_max);
	duty[2] = (uint32_t)clamp_int(t_c, 0, t_max);
	if (sector_out != NULL) {
		*sector_out = sector;
	}
}
