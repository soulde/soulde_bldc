#include "soulde_foc/foc.h"
#include "soulde_foc/can_protocol.h"
#include "soulde_foc/encoder.h"
#include "soulde_foc/platform.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool hall_table_valid(const int8_t table[8]) {
	for (uint32_t index = 0U; index < 8U; ++index) {
		if (table[index] < -1 || table[index] > 5) {
			return false;
		}
	}
	return true;
}

static bool all_finite(const float *values, size_t count) {
	for (size_t index = 0U; index < count; ++index) {
		if (!isfinite(values[index])) {
			return false;
		}
	}
	return true;
}

static bool average_current_pair(current_pair_t pair, float average[2]) {
	float raw[2];
	configure_current_sample_pair(pair);
	delay_microseconds(CURRENT_OFFSET_SETTLE_US);

	for (uint32_t i = 0U; i < CURRENT_OFFSET_DISCARD_SAMPLES; ++i) {
		if (!read_current_samples_raw(raw)) {
			return false;
		}
	}

	double sum_adc1 = 0.0;
	double sum_adc2 = 0.0;
	for (uint32_t i = 0U; i < CURRENT_OFFSET_CALIBRATION_SAMPLES; ++i) {
		if (!read_current_samples_raw(raw) || !isfinite(raw[0]) ||
				!isfinite(raw[1])) {
			return false;
		}
		sum_adc1 += raw[0];
		sum_adc2 += raw[1];
	}

	average[0] = (float)(sum_adc1 / CURRENT_OFFSET_CALIBRATION_SAMPLES);
	average[1] = (float)(sum_adc2 / CURRENT_OFFSET_CALIBRATION_SAMPLES);
	return true;
}

static bool calibrate_current_offsets(foc_t *foc) {
	float average_ab[2];
	float average_bc[2];
	if (!begin_current_offset_calibration()) {
		return false;
	}

	bool success = average_current_pair(CURRENT_PAIR_AB, average_ab) &&
			average_current_pair(CURRENT_PAIR_BC, average_bc);
	if (success) {
		foc->state.current_offsets.adc1_a = average_ab[0];
		foc->state.current_offsets.adc2_b = average_ab[1];
		foc->state.current_offsets.adc1_b = average_bc[0];
		foc->state.current_offsets.adc2_c = average_bc[1];
	}
	end_current_offset_calibration(success);
	return success;
}

void foc_default_config(foc_config_t *config) {
	if (config == NULL) {
		return;
	}

	memset(config, 0, sizeof(*config));
	config->current_kp = 0.03f;
	config->current_ki = 50.0f;
	config->current_filter_const = 0.1f;
	config->motor_ld = 10.0e-6f;
	config->motor_lq = 10.0e-6f;
	config->motor_flux_linkage = 0.00245f;
	config->mtpa_mode = MTPA_DISABLED;
	config->field_weakening_enabled = false;
	config->field_weakening_max_current = 0.0f;
	config->field_weakening_duty_start = 0.8f;
	config->field_weakening_ramp_time = 0.0f;
	config->field_weakening_q_current_factor = 0.05f;
	config->field_weakening_backoff = 2.0f;
	config->max_current = 60.0f;
	config->max_duty = 0.95f;
	config->overmod_factor = 1.0f;
	config->vd_max_fraction = 0.98f;
	config->min_bus_voltage = 8.0f;
	config->max_bus_voltage = 57.0f;
	config->absolute_max_motor_current = 130.0f;
	config->speed_kp = 0.000128625f;
	config->speed_ki = 0.00025725f;
	config->speed_integral_max = 1.5435f;
	config->position_kp = 0.25725f;
	config->position_ki = 0.0f;
	config->position_kd = 0.0025725f;
	config->position_integral_max = 1.5435f;
	config->mit_position_kp = 0.1f;
	config->mit_velocity_kd = 0.002f;
	config->angle_source = ANGLE_SOURCE_EXTERNAL;
	config->motor_resistance = 0.015f;
	config->observer_gain = 9.0e7f;
	config->observer_type = OBSERVER_MXLEMMING_LAMBDA_COMP;
	config->observer_pll_kp = 2000.0f;
	config->observer_pll_ki = 30000.0f;
	config->sensorless_transition_speed = 1500.0f;
	config->motor_pole_pairs = 7U;
	config->gear_ratio = 1.0f;
	config->can.node_id = 1U;
	config->can.nominal_baud_rate = CAN_BAUD_RATE_500K;
	config->can.fd_enabled = false;
	config->can.data_baud_rate = CAN_BAUD_RATE_2M;
	config->can.bit_rate_switch = false;
	config->dual_encoder.rotor_teeth = 47U;
	config->dual_encoder.vernier_teeth = 48U;
	config->dual_encoder.phase_error_limit = 0.03f;
	config->dual_encoder.ambiguity_margin = 0.03f;
	config->encoder_inverted = false;
	config->encoder_electrical_offset = 0.0f;
	config->encoder_index_required = false;
	config->encoder_index_search_current = 5.0f;
	config->encoder_index_search_speed = 20.0f;
	config->encoder_index_search_timeout = 10.0f;
	config->encoder_loss_timeout = 0.05f;
	const int8_t hall_table[8] = {-1, 0, 4, 5, 2, 1, 3, -1};
	memcpy(config->hall_table, hall_table, sizeof(hall_table));
	config->hall_interpolation_speed = 50.0f;
	config->hall_transition_timeout = 0.5f;
	config->hall_invalid_transition_limit = 3U;
	config->sensor_observer_validation_time = 0.05f;
	config->sensor_observer_max_phase_error = 1.0f;
	config->hfi_voltage = 3.0f;
	config->hfi_mode = HFI_MODE_V5;
	config->hfi_ambiguity = HFI_AMBIGUITY_SIX_VECTOR;
	config->hfi_samples = 16U;
	config->hfi_gain = 0.1f;
	config->hfi_max_error = 0.5f;
	config->hfi_current_hysteresis = 0.1f;
	config->stop_current_ramp = 500.0f;
	config->stop_current_threshold = 0.5f;
	config->current_off_delay = 0.1f;
	config->offset_tracking_rate = 0.1f;
	config->offset_tracking_interval = 0.01f;
	config->offset_tracking_max_error = 50.0f;
	config->sensor_start_timeout = 0.1f;
	config->sensor_start_samples = 5U;
	config->sensorless_align_current = 5.0f;
	config->sensorless_align_time = 0.2f;
	config->sensorless_start_current = 10.0f;
	config->sensorless_start_speed = 300.0f;
	config->sensorless_ramp_time = 0.5f;
	config->observer_validate_time = 0.05f;
	config->observer_flux_min_ratio = 0.2f;
	config->observer_phase_error_max = 1.0f;
	config->observer_blend_time = 0.1f;
	config->sensorless_start_timeout = 2.0f;
	config->hfi_max_electrical_speed = 400.0f;
	config->hfi_start_cycles = 4U;
	config->hfi_min_saliency = 0.1e-6f;
	config->hfi_settle_time = 0.02f;
	config->hfi_settle_current = 0.5f;
	config->hfi_settle_timeout = 0.5f;
	config->hfi_response_min = 1.0e-6f;
	config->hfi_validate_time = 0.02f;
	config->hfi_start_timeout = 1.0f;
	config->hfi_enter_speed = 200.0f;
	config->hfi_exit_speed = 300.0f;
	config->hfi_enter_time = 0.05f;
	config->hfi_exit_time = 0.05f;
	config->hfi_blend_time = 0.1f;
	config->detection_resistance_current = 5.0f;
	config->detection_settle_time = 0.2f;
	config->detection_measure_time = 0.2f;
	config->detection_min_current = 0.5f;
	config->detection_max_resistance = 10.0f;
	config->detection_inductance_current = 3.0f;
	config->detection_inductance_step_time = 0.002f;
	config->detection_min_didt = 100.0f;
	config->detection_max_inductance = 0.1f;
	config->detection_inductance_cycles = 8U;
	config->detection_flux_current = 5.0f;
	config->detection_flux_speed = 500.0f;
	config->detection_flux_ramp_time = 0.5f;
	config->detection_flux_settle_time = 0.2f;
	config->detection_flux_measure_time = 0.2f;
	config->detection_flux_min_speed = 100.0f;
	config->detection_max_flux_linkage = 1.0f;
	config->detection_hall_current = 3.0f;
	config->detection_hall_speed = 50.0f;
	config->detection_hall_rotations = 2U;
	config->detection_hall_min_samples = 10U;
	config->detection_hall_timeout = 5.0f;
	config->detection_encoder_current = 3.0f;
	config->detection_encoder_speed = 50.0f;
	config->detection_encoder_settle_time = 0.2f;
	config->detection_encoder_electrical_rotations = 4U;
	config->detection_encoder_min_motion = 0.1f;
	config->detection_encoder_max_pole_pairs = 64U;
	config->detection_encoder_timeout = 5.0f;
}

bool foc_init(foc_t *foc, const foc_config_t *config) {
	if (foc == NULL) {
		return false;
	}

	set_pwm_enabled(false);
	foc->initialized = false;
	foc->run_state = RUN_STATE_OFF;
	foc->manager.state = MOTOR_UNINITIALIZED;
	if (config == NULL) {
		return false;
	}
	const float values[] = {
		config->current_kp, config->current_ki, config->current_filter_const,
		config->motor_ld, config->motor_lq, config->motor_flux_linkage,
		config->field_weakening_max_current,
		config->field_weakening_duty_start,
		config->field_weakening_ramp_time,
		config->field_weakening_q_current_factor,
		config->field_weakening_backoff,
		config->max_current, config->max_duty, config->overmod_factor,
		config->vd_max_fraction, config->min_bus_voltage,
		config->max_bus_voltage, config->absolute_max_motor_current,
		config->speed_kp, config->speed_ki, config->speed_integral_max,
		config->position_kp, config->position_ki, config->position_kd,
		config->position_integral_max, config->mit_position_kp,
		config->mit_velocity_kd, config->motor_resistance,
		config->observer_gain, config->observer_pll_kp,
		config->observer_pll_ki, config->sensorless_transition_speed,
		config->gear_ratio, config->encoder_electrical_offset,
		config->hfi_voltage,
		config->encoder_index_search_current,
		config->encoder_index_search_speed,
		config->encoder_index_search_timeout, config->encoder_loss_timeout,
		config->hall_interpolation_speed, config->hall_transition_timeout,
		config->sensor_observer_validation_time,
		config->sensor_observer_max_phase_error,
		config->hfi_gain, config->hfi_max_error,
		config->hfi_current_hysteresis,
		config->stop_current_ramp, config->stop_current_threshold,
		config->current_off_delay,
		config->offset_tracking_rate, config->offset_tracking_interval,
		config->offset_tracking_max_error,
		config->sensor_start_timeout,
		config->sensorless_align_current, config->sensorless_align_time,
		config->sensorless_start_current, config->sensorless_start_speed,
		config->sensorless_ramp_time, config->observer_validate_time,
		config->observer_flux_min_ratio, config->observer_phase_error_max,
		config->observer_blend_time, config->sensorless_start_timeout,
		config->hfi_max_electrical_speed, config->hfi_min_saliency,
		config->hfi_settle_time, config->hfi_settle_current,
		config->hfi_settle_timeout, config->hfi_response_min,
		config->hfi_validate_time, config->hfi_start_timeout,
		config->hfi_enter_speed, config->hfi_exit_speed,
		config->hfi_enter_time, config->hfi_exit_time, config->hfi_blend_time,
		config->detection_resistance_current, config->detection_settle_time,
		config->detection_measure_time, config->detection_min_current,
		config->detection_max_resistance,
		config->detection_inductance_current,
		config->detection_inductance_step_time, config->detection_min_didt,
		config->detection_max_inductance, config->detection_flux_current,
		config->detection_flux_speed, config->detection_flux_ramp_time,
		config->detection_flux_settle_time,
		config->detection_flux_measure_time, config->detection_flux_min_speed,
		config->detection_max_flux_linkage, config->detection_hall_current,
		config->detection_hall_speed, config->detection_hall_timeout,
		config->detection_encoder_current, config->detection_encoder_speed,
		config->detection_encoder_settle_time,
		config->detection_encoder_min_motion,
		config->detection_encoder_timeout
	};
	if (!all_finite(values, sizeof(values) / sizeof(values[0])) ||
			config->decoupling_mode < DECOUPLING_DISABLED ||
			config->decoupling_mode > DECOUPLING_CROSS_BEMF ||
			config->current_kp < 0.0f || config->current_ki < 0.0f ||
			config->current_filter_const < 0.0f ||
			config->current_filter_const > 1.0f ||
			config->motor_ld <= 0.0f || config->motor_lq <= 0.0f ||
			config->motor_flux_linkage < 0.0f || config->max_current <= 0.0f ||
			config->mtpa_mode < MTPA_DISABLED ||
			config->mtpa_mode > MTPA_IQ_MEASURED ||
			config->field_weakening_max_current < 0.0f ||
			config->field_weakening_max_current > config->max_current ||
			config->field_weakening_duty_start < 0.0f ||
			config->field_weakening_duty_start >= 0.99f ||
			config->field_weakening_ramp_time < 0.0f ||
			config->field_weakening_q_current_factor < 0.0f ||
			config->field_weakening_backoff < 0.0f ||
			config->max_duty <= 0.0f || config->max_duty > 1.0f ||
			config->overmod_factor <= 0.0f || config->vd_max_fraction <= 0.0f ||
			config->vd_max_fraction > 1.0f ||
			config->min_bus_voltage <= 0.0f ||
			config->max_bus_voltage <= config->min_bus_voltage ||
			config->absolute_max_motor_current <= config->max_current ||
			config->speed_kp < 0.0f || config->speed_ki < 0.0f ||
			config->speed_integral_max < 0.0f || config->position_kp < 0.0f ||
			config->position_ki < 0.0f || config->position_kd < 0.0f ||
			config->position_integral_max < 0.0f ||
			config->mit_position_kp < 0.0f ||
			config->mit_velocity_kd < 0.0f ||
			config->angle_source < ANGLE_SOURCE_EXTERNAL ||
			config->angle_source > ANGLE_SOURCE_HFI ||
			(config->angle_source != ANGLE_SOURCE_EXTERNAL &&
			config->motor_flux_linkage <= 0.0f) ||
			(config->angle_source == ANGLE_SOURCE_HFI &&
			fabsf(config->motor_ld - config->motor_lq) <
			config->hfi_min_saliency) ||
			config->motor_resistance <= 0.0f ||
			config->observer_gain <= 0.0f || config->observer_pll_kp < 0.0f ||
			config->observer_type < OBSERVER_ORTEGA_ORIGINAL ||
			config->observer_type > OBSERVER_MXV_LAMBDA_COMP_LIN ||
			config->observer_pll_ki < 0.0f ||
			config->sensorless_transition_speed <= 0.0f ||
			config->motor_pole_pairs == 0U || config->gear_ratio <= 0.0f ||
			!can_config_valid(&config->can) ||
			(config->dual_encoder.enabled &&
			!dual_encoder_config_valid(&config->dual_encoder)) ||
			config->encoder_index_search_current <= 0.0f ||
			config->encoder_index_search_current > config->max_current ||
			config->encoder_index_search_speed == 0.0f ||
			config->encoder_index_search_timeout <= 0.0f ||
			config->encoder_loss_timeout <= 0.0f ||
			!hall_table_valid(config->hall_table) ||
			config->hall_interpolation_speed < 0.0f ||
			config->hall_transition_timeout <= 0.0f ||
			config->hall_invalid_transition_limit == 0U ||
			config->sensor_observer_validation_time <= 0.0f ||
			config->sensor_observer_max_phase_error <= 0.0f ||
			config->sensor_observer_max_phase_error > 3.14159265359f ||
			config->hfi_voltage <= 0.0f ||
			config->hfi_mode < HFI_MODE_V3 || config->hfi_mode > HFI_MODE_V5 ||
			config->hfi_ambiguity < HFI_AMBIGUITY_SIX_VECTOR ||
			config->hfi_ambiguity > HFI_AMBIGUITY_D_DOUBLE_PULSE ||
			(config->hfi_samples != 8U && config->hfi_samples != 16U &&
			config->hfi_samples != 32U) || config->hfi_gain <= 0.0f ||
			config->hfi_max_error <= 0.0f ||
			config->hfi_current_hysteresis < 0.0f ||
			config->stop_current_ramp <= 0.0f ||
			config->stop_current_threshold < 0.0f ||
			config->current_off_delay < 0.0f ||
			config->offset_tracking_rate < 0.0f ||
			config->offset_tracking_interval <= 0.0f ||
			config->offset_tracking_max_error <= 0.0f ||
			config->sensor_start_timeout <= 0.0f ||
			config->sensor_start_samples == 0U ||
			config->sensorless_align_current < 0.0f ||
			config->sensorless_align_current > config->max_current ||
			config->sensorless_align_time <= 0.0f ||
			config->sensorless_start_current <= 0.0f ||
			config->sensorless_start_current > config->max_current ||
			config->sensorless_start_speed <= 0.0f ||
			config->sensorless_ramp_time <= 0.0f ||
			config->observer_validate_time <= 0.0f ||
			config->observer_flux_min_ratio <= 0.0f ||
			config->observer_flux_min_ratio > 1.0f ||
			config->observer_phase_error_max <= 0.0f ||
			config->observer_phase_error_max > 3.14159265359f ||
			config->observer_blend_time <= 0.0f ||
			config->sensorless_start_timeout <= config->sensorless_align_time +
			config->sensorless_ramp_time + config->observer_validate_time ||
			config->hfi_max_electrical_speed <= 0.0f ||
			config->hfi_start_cycles == 0U || config->hfi_min_saliency <= 0.0f ||
			config->hfi_settle_time < 0.0f ||
			config->hfi_settle_current < 0.0f ||
			config->hfi_settle_timeout <= config->hfi_settle_time ||
			config->hfi_response_min <= 0.0f ||
			config->hfi_validate_time <= 0.0f ||
			config->hfi_start_timeout <= config->hfi_settle_timeout +
			config->hfi_validate_time || config->hfi_enter_speed < 0.0f ||
			config->hfi_exit_speed <= config->hfi_enter_speed ||
			config->hfi_exit_speed >= config->hfi_max_electrical_speed ||
			config->hfi_enter_time <= 0.0f || config->hfi_exit_time <= 0.0f ||
			config->hfi_blend_time <= 0.0f ||
			config->detection_resistance_current <= 0.0f ||
			config->detection_resistance_current > config->max_current ||
			config->detection_settle_time < 0.0f ||
			config->detection_measure_time <= 0.0f ||
			config->detection_min_current <= 0.0f ||
			config->detection_min_current >
			config->detection_resistance_current ||
			config->detection_max_resistance <= 0.0f ||
			config->detection_inductance_current <= 0.0f ||
			config->detection_inductance_current > config->max_current ||
			config->detection_inductance_step_time <= 0.0f ||
			config->detection_min_didt <= 0.0f ||
			config->detection_max_inductance <= 0.0f ||
			config->detection_inductance_cycles == 0U ||
			config->detection_flux_current <= 0.0f ||
			config->detection_flux_current > config->max_current ||
			config->detection_flux_speed <= 0.0f ||
			config->detection_flux_ramp_time <= 0.0f ||
			config->detection_flux_settle_time < 0.0f ||
			config->detection_flux_measure_time <= 0.0f ||
			config->detection_flux_min_speed <= 0.0f ||
			config->detection_flux_min_speed >= config->detection_flux_speed ||
			config->detection_max_flux_linkage <= 0.0f ||
			config->detection_hall_current <= 0.0f ||
			config->detection_hall_current > config->max_current ||
			config->detection_hall_speed <= 0.0f ||
			config->detection_hall_rotations == 0U ||
			config->detection_hall_min_samples == 0U ||
			config->detection_hall_timeout <= 6.28318530718f *
			(float)config->detection_hall_rotations /
			config->detection_hall_speed ||
			config->detection_encoder_current <= 0.0f ||
			config->detection_encoder_current > config->max_current ||
			config->detection_encoder_speed <= 0.0f ||
			config->detection_encoder_settle_time < 0.0f ||
			config->detection_encoder_electrical_rotations == 0U ||
			config->detection_encoder_min_motion <= 0.0f ||
			config->detection_encoder_max_pole_pairs == 0U ||
			config->detection_encoder_timeout <=
			config->detection_encoder_settle_time + 6.28318530718f *
			(float)config->detection_encoder_electrical_rotations /
			config->detection_encoder_speed) {
		return false;
	}

	memset(foc, 0, sizeof(*foc));
	foc->config = *config;
	foc->state.bus_voltage = config->min_bus_voltage;
	foc->state.current_limit = config->max_current;
	foc->state.observer_flux_alpha = config->motor_flux_linkage;
	foc->state.observer_lambda = config->motor_flux_linkage;
	foc->state.hall_previous_sector = -1;
	foc->manager.state = MOTOR_CALIBRATING_OFFSETS;
	if (config->dual_encoder.enabled) {
		float encoder_a = read_position();
		float encoder_b = read_secondary_position();
		float absolute_position;
		if (!decode_absolute_position(&config->dual_encoder, encoder_a,
				encoder_b, &absolute_position)) {
			foc->fault = FAULT_ENCODER_INVALID;
			foc->manager.state = MOTOR_UNINITIALIZED;
			notify_fault(foc->fault);
			return false;
		}
		float corrected_a = correct_encoder_position(
				&config->dual_encoder.encoder_a, encoder_a);
		foc->state.position = corrected_a;
		foc->state.mechanical_position_valid = true;
		foc->state.mechanical_position_initialized = true;
		foc->state.mechanical_position_previous = corrected_a;
		foc->state.mechanical_position_accumulated = absolute_position;
		foc->state.output_position = absolute_position / config->gear_ratio;
	}
	write_pwm_duty(foc->state.duty, PWM_PERIOD_TICKS);
	if (!calibrate_current_offsets(foc)) {
		set_pwm_enabled(false);
		foc->manager.state = MOTOR_UNINITIALIZED;
		return false;
	}
	foc->state.current_pair = CURRENT_PAIR_AB;
	configure_current_sample_pair(CURRENT_PAIR_AB);
	foc->initialized = true;
	foc->manager.state = MOTOR_DISABLED;
	return true;
}

void foc_reset(foc_t *foc) {
	if (foc == NULL) {
		return;
	}

	foc_config_t config = foc->config;
	current_offsets_t current_offsets = foc->state.current_offsets;
	bool initialized = foc->initialized;
	fault_code_t fault = foc->fault;
	memset(foc, 0, sizeof(*foc));
	foc->config = config;
	foc->state.current_offsets = current_offsets;
	foc->initialized = initialized;
	foc->fault = fault;
	foc->manager.state = fault == FAULT_NONE ? MOTOR_DISABLED :
			MOTOR_FAULT_LATCHED;
	foc->state.bus_voltage = config.min_bus_voltage;
	foc->state.current_limit = config.max_current;
	foc->state.hall_previous_sector = -1;
	foc->state.observer_flux_alpha = config.motor_flux_linkage;
	foc->state.observer_lambda = config.motor_flux_linkage;
	foc->state.current_pair = CURRENT_PAIR_AB;
	configure_current_sample_pair(CURRENT_PAIR_AB);
	write_pwm_duty(foc->state.duty, PWM_PERIOD_TICKS);
	set_pwm_enabled(false);
}
