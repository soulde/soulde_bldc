#include "soulde_foc/encoder.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

#define PI 3.14159265359f
#define TWO_PI 6.28318530718f

static float normalize_position(float position) {
	position = fmodf(position, TWO_PI);
	return position < 0.0f ? position + TWO_PI : position;
}

static float position_error(float first, float second) {
	float error = normalize_position(first - second);
	return error > PI ? error - TWO_PI : error;
}

static uint16_t greatest_common_divisor(uint16_t first, uint16_t second) {
	while (second != 0U) {
		uint16_t remainder = first % second;
		first = second;
		second = remainder;
	}
	return first;
}

static bool calibration_valid(const encoder_calibration_t *calibration) {
	if (!isfinite(calibration->offset)) {
		return false;
	}
	if (!calibration->calibrated) {
		return true;
	}
	for (uint32_t i = 0U; i < ENCODER_CORRECTION_TABLE_SIZE; ++i) {
		if (!isfinite(calibration->correction[i])) {
			return false;
		}
	}
	return true;
}

bool dual_encoder_config_valid(const dual_encoder_config_t *config) {
	return config != NULL && config->rotor_teeth > 0U &&
			config->vernier_teeth > 0U &&
			isfinite(config->phase_error_limit) &&
			config->phase_error_limit > 0.0f &&
			config->phase_error_limit <= PI &&
			isfinite(config->ambiguity_margin) &&
			config->ambiguity_margin > 0.0f &&
			config->ambiguity_margin <= PI &&
			calibration_valid(&config->encoder_a) &&
			calibration_valid(&config->encoder_b);
}

float correct_encoder_position(const encoder_calibration_t *calibration,
		float position) {
	float raw = normalize_position(position);
	float corrected = raw;
	if (calibration->calibrated) {
		float table_position = raw * (float)ENCODER_CORRECTION_TABLE_SIZE /
				TWO_PI;
		uint32_t lower = (uint32_t)table_position;
		uint32_t upper = (lower + 1U) % ENCODER_CORRECTION_TABLE_SIZE;
		float fraction = table_position - (float)lower;
		corrected += calibration->correction[lower] +
				(calibration->correction[upper] -
				calibration->correction[lower]) * fraction;
	}
	if (calibration->inverted) {
		corrected = -corrected;
	}
	return normalize_position(corrected + calibration->offset);
}

bool decode_absolute_position(const dual_encoder_config_t *config,
		float encoder_a, float encoder_b, float *position) {
	if (!dual_encoder_config_valid(config) || position == NULL ||
			!isfinite(encoder_a) || !isfinite(encoder_b)) {
		return false;
	}
	float first = correct_encoder_position(&config->encoder_a, encoder_a);
	float second = correct_encoder_position(&config->encoder_b, encoder_b);
	uint16_t divisor = greatest_common_divisor(config->rotor_teeth,
			config->vernier_teeth);
	uint32_t turns = config->vernier_teeth / divisor;
	float best_error = FLT_MAX;
	float second_error = FLT_MAX;
	uint32_t best_turn = 0U;

	for (uint32_t turn = 0U; turn < turns; ++turn) {
		float candidate = first + TWO_PI * (float)turn;
		float predicted = normalize_position(candidate *
				(float)config->rotor_teeth /
				(float)config->vernier_teeth);
		float error = fabsf(position_error(predicted, second));
		if (error < best_error) {
			second_error = best_error;
			best_error = error;
			best_turn = turn;
		} else if (error < second_error) {
			second_error = error;
		}
	}

	if (best_error > config->phase_error_limit ||
			second_error - best_error < config->ambiguity_margin) {
		return false;
	}
	*position = first + TWO_PI * (float)best_turn;
	return true;
}
