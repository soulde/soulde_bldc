#include "soulde_foc/host_parameters.h"
#include "soulde_foc/can_protocol.h"
#include "soulde_foc/encoder.h"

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

void host_parameters_default(host_parameters_t *parameters) {
	if (parameters == NULL) {
		return;
	}

	parameters->current_kp = 0.03f;
	parameters->current_ki = 50.0f;
	parameters->current_filter_const = 0.1f;
	parameters->motor_ld = 10.0e-6f;
	parameters->motor_lq = 10.0e-6f;
	parameters->motor_flux_linkage = 0.00245f;
	parameters->decoupling_mode = DECOUPLING_DISABLED;
	parameters->mtpa_mode = MTPA_DISABLED;
	parameters->field_weakening_enabled = false;
	parameters->field_weakening_max_current = 0.0f;
	parameters->field_weakening_duty_start = 0.8f;
	parameters->field_weakening_ramp_time = 0.0f;
	parameters->field_weakening_q_current_factor = 0.05f;
	parameters->field_weakening_backoff = 2.0f;
	parameters->max_current = 60.0f;
	parameters->max_duty = 0.95f;
	parameters->overmod_factor = 1.0f;
	parameters->vd_max_fraction = 0.98f;
	parameters->min_bus_voltage = 8.0f;
	parameters->max_bus_voltage = 57.0f;
	parameters->absolute_max_motor_current = 130.0f;
	parameters->speed_kp = 0.000128625f;
	parameters->speed_ki = 0.00025725f;
	parameters->speed_integral_max = 1.5435f;
	parameters->position_kp = 0.25725f;
	parameters->position_ki = 0.0f;
	parameters->position_kd = 0.0025725f;
	parameters->position_integral_max = 1.5435f;
	parameters->mit_position_kp = 0.1f;
	parameters->mit_velocity_kd = 0.002f;
	parameters->angle_source = ANGLE_SOURCE_EXTERNAL;
	parameters->motor_resistance = 0.015f;
	parameters->observer_gain = 9.0e7f;
	parameters->observer_type = OBSERVER_MXLEMMING_LAMBDA_COMP;
	parameters->observer_pll_kp = 2000.0f;
	parameters->observer_pll_ki = 30000.0f;
	parameters->sensorless_transition_speed = 1500.0f;
	parameters->motor_pole_pairs = 7U;
	parameters->gear_ratio = 1.0f;
	parameters->can.node_id = 1U;
	parameters->can.nominal_baud_rate = CAN_BAUD_RATE_500K;
	parameters->can.fd_enabled = false;
	parameters->can.data_baud_rate = CAN_BAUD_RATE_2M;
	parameters->can.bit_rate_switch = false;
	memset(&parameters->dual_encoder, 0, sizeof(parameters->dual_encoder));
	parameters->dual_encoder.rotor_teeth = 47U;
	parameters->dual_encoder.vernier_teeth = 48U;
	parameters->dual_encoder.phase_error_limit = 0.03f;
	parameters->dual_encoder.ambiguity_margin = 0.03f;
	parameters->encoder_inverted = false;
	parameters->encoder_electrical_offset = 0.0f;
	parameters->encoder_index_required = false;
	parameters->encoder_index_search_current = 5.0f;
	parameters->encoder_index_search_speed = 20.0f;
	parameters->encoder_index_search_timeout = 10.0f;
	parameters->encoder_loss_timeout = 0.05f;
	const int8_t hall_table[8] = {-1, 0, 4, 5, 2, 1, 3, -1};
	memcpy(parameters->hall_table, hall_table, sizeof(hall_table));
	parameters->hall_interpolation_speed = 50.0f;
	parameters->hall_transition_timeout = 0.5f;
	parameters->hall_invalid_transition_limit = 3U;
	parameters->sensor_observer_validation_time = 0.05f;
	parameters->sensor_observer_max_phase_error = 1.0f;
	parameters->hfi_voltage = 3.0f;
	parameters->hfi_mode = HFI_MODE_V5;
	parameters->hfi_ambiguity = HFI_AMBIGUITY_SIX_VECTOR;
	parameters->hfi_samples = 16U;
	parameters->hfi_gain = 0.1f;
	parameters->hfi_max_error = 0.5f;
	parameters->hfi_current_hysteresis = 0.1f;
	parameters->stop_current_ramp = 500.0f;
	parameters->stop_current_threshold = 0.5f;
	parameters->current_off_delay = 0.1f;
	parameters->offset_tracking_rate = 0.1f;
	parameters->offset_tracking_interval = 0.01f;
	parameters->offset_tracking_max_error = 50.0f;
	parameters->sensor_start_timeout = 0.1f;
	parameters->sensor_start_samples = 5U;
	parameters->sensorless_align_current = 5.0f;
	parameters->sensorless_align_time = 0.2f;
	parameters->sensorless_start_current = 10.0f;
	parameters->sensorless_start_speed = 300.0f;
	parameters->sensorless_ramp_time = 0.5f;
	parameters->observer_validate_time = 0.05f;
	parameters->observer_flux_min_ratio = 0.2f;
	parameters->observer_phase_error_max = 1.0f;
	parameters->observer_blend_time = 0.1f;
	parameters->sensorless_start_timeout = 2.0f;
	parameters->hfi_max_electrical_speed = 400.0f;
	parameters->hfi_start_cycles = 4U;
	parameters->hfi_min_saliency = 0.1e-6f;
	parameters->hfi_settle_time = 0.02f;
	parameters->hfi_settle_current = 0.5f;
	parameters->hfi_settle_timeout = 0.5f;
	parameters->hfi_response_min = 1.0e-6f;
	parameters->hfi_validate_time = 0.02f;
	parameters->hfi_start_timeout = 1.0f;
	parameters->hfi_enter_speed = 200.0f;
	parameters->hfi_exit_speed = 300.0f;
	parameters->hfi_enter_time = 0.05f;
	parameters->hfi_exit_time = 0.05f;
	parameters->hfi_blend_time = 0.1f;
	parameters->detection_resistance_current = 5.0f;
	parameters->detection_settle_time = 0.2f;
	parameters->detection_measure_time = 0.2f;
	parameters->detection_min_current = 0.5f;
	parameters->detection_max_resistance = 10.0f;
	parameters->detection_inductance_current = 3.0f;
	parameters->detection_inductance_step_time = 0.002f;
	parameters->detection_min_didt = 100.0f;
	parameters->detection_max_inductance = 0.1f;
	parameters->detection_inductance_cycles = 8U;
	parameters->detection_flux_current = 5.0f;
	parameters->detection_flux_speed = 500.0f;
	parameters->detection_flux_ramp_time = 0.5f;
	parameters->detection_flux_settle_time = 0.2f;
	parameters->detection_flux_measure_time = 0.2f;
	parameters->detection_flux_min_speed = 100.0f;
	parameters->detection_max_flux_linkage = 1.0f;
	parameters->detection_hall_current = 3.0f;
	parameters->detection_hall_speed = 50.0f;
	parameters->detection_hall_rotations = 2U;
	parameters->detection_hall_min_samples = 10U;
	parameters->detection_hall_timeout = 5.0f;
	parameters->detection_encoder_current = 3.0f;
	parameters->detection_encoder_speed = 50.0f;
	parameters->detection_encoder_settle_time = 0.2f;
	parameters->detection_encoder_electrical_rotations = 4U;
	parameters->detection_encoder_min_motion = 0.1f;
	parameters->detection_encoder_max_pole_pairs = 64U;
	parameters->detection_encoder_timeout = 5.0f;
}

bool host_parameters_validate(const host_parameters_t *parameters) {
	if (parameters == NULL ||
			parameters->decoupling_mode < DECOUPLING_DISABLED ||
			parameters->decoupling_mode > DECOUPLING_CROSS_BEMF) {
		return false;
	}
	const float values[] = {
		parameters->current_kp, parameters->current_ki,
		parameters->current_filter_const, parameters->motor_ld,
		parameters->motor_lq, parameters->motor_flux_linkage,
		parameters->field_weakening_max_current,
		parameters->field_weakening_duty_start,
		parameters->field_weakening_ramp_time,
		parameters->field_weakening_q_current_factor,
		parameters->field_weakening_backoff,
		parameters->max_current, parameters->max_duty,
		parameters->overmod_factor, parameters->vd_max_fraction,
		parameters->min_bus_voltage, parameters->max_bus_voltage,
		parameters->absolute_max_motor_current, parameters->speed_kp,
		parameters->speed_ki, parameters->speed_integral_max,
		parameters->position_kp, parameters->position_ki,
		parameters->position_kd, parameters->position_integral_max,
		parameters->mit_position_kp, parameters->mit_velocity_kd,
		parameters->motor_resistance, parameters->observer_gain,
		parameters->observer_pll_kp, parameters->observer_pll_ki,
		parameters->sensorless_transition_speed,
		parameters->gear_ratio, parameters->encoder_electrical_offset,
		parameters->hfi_voltage,
		parameters->encoder_index_search_current,
		parameters->encoder_index_search_speed,
		parameters->encoder_index_search_timeout,
		parameters->encoder_loss_timeout,
		parameters->hall_interpolation_speed,
		parameters->hall_transition_timeout,
		parameters->sensor_observer_validation_time,
		parameters->sensor_observer_max_phase_error,
		parameters->hfi_gain, parameters->hfi_max_error,
		parameters->hfi_current_hysteresis,
		parameters->stop_current_ramp, parameters->stop_current_threshold,
		parameters->current_off_delay,
		parameters->offset_tracking_rate,
		parameters->offset_tracking_interval,
		parameters->offset_tracking_max_error,
		parameters->sensor_start_timeout,
		parameters->sensorless_align_current,
		parameters->sensorless_align_time,
		parameters->sensorless_start_current,
		parameters->sensorless_start_speed, parameters->sensorless_ramp_time,
		parameters->observer_validate_time,
		parameters->observer_flux_min_ratio,
		parameters->observer_phase_error_max,
		parameters->observer_blend_time,
		parameters->sensorless_start_timeout,
		parameters->hfi_max_electrical_speed,
		parameters->hfi_min_saliency, parameters->hfi_settle_time,
		parameters->hfi_settle_current, parameters->hfi_settle_timeout,
		parameters->hfi_response_min, parameters->hfi_validate_time,
		parameters->hfi_start_timeout, parameters->hfi_enter_speed,
		parameters->hfi_exit_speed, parameters->hfi_enter_time,
		parameters->hfi_exit_time, parameters->hfi_blend_time,
		parameters->detection_resistance_current,
		parameters->detection_settle_time,
		parameters->detection_measure_time,
		parameters->detection_min_current,
		parameters->detection_max_resistance,
		parameters->detection_inductance_current,
		parameters->detection_inductance_step_time,
		parameters->detection_min_didt,
		parameters->detection_max_inductance,
		parameters->detection_flux_current,
		parameters->detection_flux_speed,
		parameters->detection_flux_ramp_time,
		parameters->detection_flux_settle_time,
		parameters->detection_flux_measure_time,
		parameters->detection_flux_min_speed,
		parameters->detection_max_flux_linkage,
		parameters->detection_hall_current,
		parameters->detection_hall_speed,
		parameters->detection_hall_timeout,
		parameters->detection_encoder_current,
		parameters->detection_encoder_speed,
		parameters->detection_encoder_settle_time,
		parameters->detection_encoder_min_motion,
		parameters->detection_encoder_timeout
	};

	return all_finite(values, sizeof(values) / sizeof(values[0])) &&
			parameters->current_kp >= 0.0f && parameters->current_ki >= 0.0f &&
			parameters->current_filter_const >= 0.0f &&
			parameters->current_filter_const <= 1.0f &&
			parameters->motor_ld > 0.0f && parameters->motor_lq > 0.0f &&
			parameters->motor_flux_linkage >= 0.0f &&
			parameters->mtpa_mode >= MTPA_DISABLED &&
			parameters->mtpa_mode <= MTPA_IQ_MEASURED &&
			parameters->field_weakening_max_current >= 0.0f &&
			parameters->field_weakening_max_current <= parameters->max_current &&
			parameters->field_weakening_duty_start >= 0.0f &&
			parameters->field_weakening_duty_start < 0.99f &&
			parameters->field_weakening_ramp_time >= 0.0f &&
			parameters->field_weakening_q_current_factor >= 0.0f &&
			parameters->field_weakening_backoff >= 0.0f &&
			parameters->max_current > 0.0f && parameters->max_duty > 0.0f &&
			parameters->max_duty <= 1.0f &&
			parameters->overmod_factor > 0.0f &&
			parameters->vd_max_fraction > 0.0f &&
			parameters->vd_max_fraction <= 1.0f &&
			parameters->min_bus_voltage > 0.0f &&
			parameters->max_bus_voltage > parameters->min_bus_voltage &&
			parameters->absolute_max_motor_current > parameters->max_current &&
			parameters->speed_kp >= 0.0f && parameters->speed_ki >= 0.0f &&
			parameters->speed_integral_max >= 0.0f &&
			parameters->position_kp >= 0.0f && parameters->position_ki >= 0.0f &&
			parameters->position_kd >= 0.0f &&
			parameters->position_integral_max >= 0.0f &&
			parameters->mit_position_kp >= 0.0f &&
			parameters->mit_velocity_kd >= 0.0f &&
			parameters->angle_source >= ANGLE_SOURCE_EXTERNAL &&
			parameters->angle_source <= ANGLE_SOURCE_HFI &&
			(parameters->angle_source == ANGLE_SOURCE_EXTERNAL ||
			parameters->motor_flux_linkage > 0.0f) &&
			(parameters->angle_source != ANGLE_SOURCE_HFI ||
			fabsf(parameters->motor_ld - parameters->motor_lq) >=
			parameters->hfi_min_saliency) &&
			parameters->motor_resistance > 0.0f &&
			parameters->observer_gain > 0.0f &&
			parameters->observer_type >= OBSERVER_ORTEGA_ORIGINAL &&
			parameters->observer_type <= OBSERVER_MXV_LAMBDA_COMP_LIN &&
			parameters->observer_pll_kp >= 0.0f &&
			parameters->observer_pll_ki >= 0.0f &&
			parameters->sensorless_transition_speed > 0.0f &&
			parameters->motor_pole_pairs > 0U && parameters->gear_ratio > 0.0f &&
			can_config_valid(&parameters->can) &&
			(!parameters->dual_encoder.enabled ||
			dual_encoder_config_valid(&parameters->dual_encoder)) &&
			parameters->encoder_index_search_current > 0.0f &&
			parameters->encoder_index_search_current <= parameters->max_current &&
			parameters->encoder_index_search_speed != 0.0f &&
			parameters->encoder_index_search_timeout > 0.0f &&
			parameters->encoder_loss_timeout > 0.0f &&
			hall_table_valid(parameters->hall_table) &&
			parameters->hall_interpolation_speed >= 0.0f &&
			parameters->hall_transition_timeout > 0.0f &&
			parameters->hall_invalid_transition_limit > 0U &&
			parameters->sensor_observer_validation_time > 0.0f &&
			parameters->sensor_observer_max_phase_error > 0.0f &&
			parameters->sensor_observer_max_phase_error <= 3.14159265359f &&
			parameters->hfi_voltage > 0.0f &&
			parameters->hfi_mode >= HFI_MODE_V3 &&
			parameters->hfi_mode <= HFI_MODE_V5 &&
			parameters->hfi_ambiguity >= HFI_AMBIGUITY_SIX_VECTOR &&
			parameters->hfi_ambiguity <= HFI_AMBIGUITY_D_DOUBLE_PULSE &&
			(parameters->hfi_samples == 8U || parameters->hfi_samples == 16U ||
			parameters->hfi_samples == 32U) && parameters->hfi_gain > 0.0f &&
			parameters->hfi_max_error > 0.0f &&
			parameters->hfi_current_hysteresis >= 0.0f &&
			parameters->stop_current_ramp > 0.0f &&
			parameters->stop_current_threshold >= 0.0f &&
			parameters->current_off_delay >= 0.0f &&
			parameters->offset_tracking_rate >= 0.0f &&
			parameters->offset_tracking_interval > 0.0f &&
			parameters->offset_tracking_max_error > 0.0f &&
			parameters->sensor_start_timeout > 0.0f &&
			parameters->sensor_start_samples > 0U &&
			parameters->sensorless_align_current >= 0.0f &&
			parameters->sensorless_align_current <= parameters->max_current &&
			parameters->sensorless_align_time > 0.0f &&
			parameters->sensorless_start_current > 0.0f &&
			parameters->sensorless_start_speed > 0.0f &&
			parameters->sensorless_ramp_time > 0.0f &&
			parameters->observer_validate_time > 0.0f &&
			parameters->observer_flux_min_ratio > 0.0f &&
			parameters->observer_flux_min_ratio <= 1.0f &&
			parameters->observer_phase_error_max > 0.0f &&
			parameters->observer_phase_error_max <= 3.14159265359f &&
			parameters->observer_blend_time > 0.0f &&
			parameters->sensorless_start_timeout >
			parameters->sensorless_align_time +
			parameters->sensorless_ramp_time +
			parameters->observer_validate_time &&
			parameters->hfi_max_electrical_speed > 0.0f &&
			parameters->hfi_start_cycles > 0U &&
			parameters->hfi_min_saliency > 0.0f &&
			parameters->hfi_settle_time >= 0.0f &&
			parameters->hfi_settle_current >= 0.0f &&
			parameters->hfi_settle_timeout > parameters->hfi_settle_time &&
			parameters->hfi_response_min > 0.0f &&
			parameters->hfi_validate_time > 0.0f &&
			parameters->hfi_start_timeout > parameters->hfi_settle_timeout +
			parameters->hfi_validate_time &&
			parameters->hfi_enter_speed >= 0.0f &&
			parameters->hfi_exit_speed > parameters->hfi_enter_speed &&
			parameters->hfi_exit_speed < parameters->hfi_max_electrical_speed &&
			parameters->hfi_enter_time > 0.0f &&
			parameters->hfi_exit_time > 0.0f &&
			parameters->hfi_blend_time > 0.0f &&
			parameters->detection_resistance_current > 0.0f &&
			parameters->detection_resistance_current <= parameters->max_current &&
			parameters->detection_settle_time >= 0.0f &&
			parameters->detection_measure_time > 0.0f &&
			parameters->detection_min_current > 0.0f &&
			parameters->detection_min_current <=
			parameters->detection_resistance_current &&
			parameters->detection_max_resistance > 0.0f &&
			parameters->detection_inductance_current > 0.0f &&
			parameters->detection_inductance_current <= parameters->max_current &&
			parameters->detection_inductance_step_time > 0.0f &&
			parameters->detection_min_didt > 0.0f &&
			parameters->detection_max_inductance > 0.0f &&
			parameters->detection_inductance_cycles > 0U &&
			parameters->detection_flux_current > 0.0f &&
			parameters->detection_flux_current <= parameters->max_current &&
			parameters->detection_flux_speed > 0.0f &&
			parameters->detection_flux_ramp_time > 0.0f &&
			parameters->detection_flux_settle_time >= 0.0f &&
			parameters->detection_flux_measure_time > 0.0f &&
			parameters->detection_flux_min_speed > 0.0f &&
			parameters->detection_flux_min_speed <
			parameters->detection_flux_speed &&
			parameters->detection_max_flux_linkage > 0.0f &&
			parameters->detection_hall_current > 0.0f &&
			parameters->detection_hall_current <= parameters->max_current &&
			parameters->detection_hall_speed > 0.0f &&
			parameters->detection_hall_rotations > 0U &&
			parameters->detection_hall_min_samples > 0U &&
			parameters->detection_hall_timeout >
			6.28318530718f * (float)parameters->detection_hall_rotations /
			parameters->detection_hall_speed &&
			parameters->detection_encoder_current > 0.0f &&
			parameters->detection_encoder_current <= parameters->max_current &&
			parameters->detection_encoder_speed > 0.0f &&
			parameters->detection_encoder_settle_time >= 0.0f &&
			parameters->detection_encoder_electrical_rotations > 0U &&
			parameters->detection_encoder_min_motion > 0.0f &&
			parameters->detection_encoder_max_pole_pairs > 0U &&
			parameters->detection_encoder_timeout >
			parameters->detection_encoder_settle_time + 6.28318530718f *
			(float)parameters->detection_encoder_electrical_rotations /
			parameters->detection_encoder_speed;
}

bool apply_host_parameters(foc_config_t *config,
		const host_parameters_t *parameters) {
	if (config == NULL || !host_parameters_validate(parameters)) {
		return false;
	}

	/* Validate first, then update as one logical transaction. */
	foc_config_t updated = *config;
	updated.current_kp = parameters->current_kp;
	updated.current_ki = parameters->current_ki;
	updated.current_filter_const = parameters->current_filter_const;
	updated.motor_ld = parameters->motor_ld;
	updated.motor_lq = parameters->motor_lq;
	updated.motor_flux_linkage = parameters->motor_flux_linkage;
	updated.decoupling_mode = parameters->decoupling_mode;
	updated.mtpa_mode = parameters->mtpa_mode;
	updated.field_weakening_enabled = parameters->field_weakening_enabled;
	updated.field_weakening_max_current =
			parameters->field_weakening_max_current;
	updated.field_weakening_duty_start =
			parameters->field_weakening_duty_start;
	updated.field_weakening_ramp_time =
			parameters->field_weakening_ramp_time;
	updated.field_weakening_q_current_factor =
			parameters->field_weakening_q_current_factor;
	updated.field_weakening_backoff = parameters->field_weakening_backoff;
	updated.max_current = parameters->max_current;
	updated.max_duty = parameters->max_duty;
	updated.overmod_factor = parameters->overmod_factor;
	updated.vd_max_fraction = parameters->vd_max_fraction;
	updated.min_bus_voltage = parameters->min_bus_voltage;
	updated.max_bus_voltage = parameters->max_bus_voltage;
	updated.absolute_max_motor_current = parameters->absolute_max_motor_current;
	updated.speed_kp = parameters->speed_kp;
	updated.speed_ki = parameters->speed_ki;
	updated.speed_integral_max = parameters->speed_integral_max;
	updated.position_kp = parameters->position_kp;
	updated.position_ki = parameters->position_ki;
	updated.position_kd = parameters->position_kd;
	updated.position_integral_max = parameters->position_integral_max;
	updated.mit_position_kp = parameters->mit_position_kp;
	updated.mit_velocity_kd = parameters->mit_velocity_kd;
	updated.angle_source = parameters->angle_source;
	updated.motor_resistance = parameters->motor_resistance;
	updated.observer_gain = parameters->observer_gain;
	updated.observer_type = parameters->observer_type;
	updated.observer_pll_kp = parameters->observer_pll_kp;
	updated.observer_pll_ki = parameters->observer_pll_ki;
	updated.sensorless_transition_speed = parameters->sensorless_transition_speed;
	updated.motor_pole_pairs = parameters->motor_pole_pairs;
	updated.gear_ratio = parameters->gear_ratio;
	updated.can = parameters->can;
	updated.dual_encoder = parameters->dual_encoder;
	updated.encoder_inverted = parameters->encoder_inverted;
	updated.encoder_electrical_offset = parameters->encoder_electrical_offset;
	updated.encoder_index_required = parameters->encoder_index_required;
	updated.encoder_index_search_current =
			parameters->encoder_index_search_current;
	updated.encoder_index_search_speed = parameters->encoder_index_search_speed;
	updated.encoder_index_search_timeout =
			parameters->encoder_index_search_timeout;
	updated.encoder_loss_timeout = parameters->encoder_loss_timeout;
	memcpy(updated.hall_table, parameters->hall_table,
			sizeof(updated.hall_table));
	updated.hall_interpolation_speed = parameters->hall_interpolation_speed;
	updated.hall_transition_timeout = parameters->hall_transition_timeout;
	updated.hall_invalid_transition_limit =
			parameters->hall_invalid_transition_limit;
	updated.sensor_observer_validation_time =
			parameters->sensor_observer_validation_time;
	updated.sensor_observer_max_phase_error =
			parameters->sensor_observer_max_phase_error;
	updated.hfi_voltage = parameters->hfi_voltage;
	updated.hfi_mode = parameters->hfi_mode;
	updated.hfi_ambiguity = parameters->hfi_ambiguity;
	updated.hfi_samples = parameters->hfi_samples;
	updated.hfi_gain = parameters->hfi_gain;
	updated.hfi_max_error = parameters->hfi_max_error;
	updated.hfi_current_hysteresis = parameters->hfi_current_hysteresis;
	updated.stop_current_ramp = parameters->stop_current_ramp;
	updated.stop_current_threshold = parameters->stop_current_threshold;
	updated.current_off_delay = parameters->current_off_delay;
	updated.offset_tracking_rate = parameters->offset_tracking_rate;
	updated.offset_tracking_interval = parameters->offset_tracking_interval;
	updated.offset_tracking_max_error = parameters->offset_tracking_max_error;
	updated.sensor_start_timeout = parameters->sensor_start_timeout;
	updated.sensor_start_samples = parameters->sensor_start_samples;
	updated.sensorless_align_current = parameters->sensorless_align_current;
	updated.sensorless_align_time = parameters->sensorless_align_time;
	updated.sensorless_start_current = parameters->sensorless_start_current;
	updated.sensorless_start_speed = parameters->sensorless_start_speed;
	updated.sensorless_ramp_time = parameters->sensorless_ramp_time;
	updated.observer_validate_time = parameters->observer_validate_time;
	updated.observer_flux_min_ratio = parameters->observer_flux_min_ratio;
	updated.observer_phase_error_max = parameters->observer_phase_error_max;
	updated.observer_blend_time = parameters->observer_blend_time;
	updated.sensorless_start_timeout = parameters->sensorless_start_timeout;
	updated.hfi_max_electrical_speed = parameters->hfi_max_electrical_speed;
	updated.hfi_start_cycles = parameters->hfi_start_cycles;
	updated.hfi_min_saliency = parameters->hfi_min_saliency;
	updated.hfi_settle_time = parameters->hfi_settle_time;
	updated.hfi_settle_current = parameters->hfi_settle_current;
	updated.hfi_settle_timeout = parameters->hfi_settle_timeout;
	updated.hfi_response_min = parameters->hfi_response_min;
	updated.hfi_validate_time = parameters->hfi_validate_time;
	updated.hfi_start_timeout = parameters->hfi_start_timeout;
	updated.hfi_enter_speed = parameters->hfi_enter_speed;
	updated.hfi_exit_speed = parameters->hfi_exit_speed;
	updated.hfi_enter_time = parameters->hfi_enter_time;
	updated.hfi_exit_time = parameters->hfi_exit_time;
	updated.hfi_blend_time = parameters->hfi_blend_time;
	updated.detection_resistance_current =
			parameters->detection_resistance_current;
	updated.detection_settle_time = parameters->detection_settle_time;
	updated.detection_measure_time = parameters->detection_measure_time;
	updated.detection_min_current = parameters->detection_min_current;
	updated.detection_max_resistance = parameters->detection_max_resistance;
	updated.detection_inductance_current =
			parameters->detection_inductance_current;
	updated.detection_inductance_step_time =
			parameters->detection_inductance_step_time;
	updated.detection_min_didt = parameters->detection_min_didt;
	updated.detection_max_inductance = parameters->detection_max_inductance;
	updated.detection_inductance_cycles =
			parameters->detection_inductance_cycles;
	updated.detection_flux_current = parameters->detection_flux_current;
	updated.detection_flux_speed = parameters->detection_flux_speed;
	updated.detection_flux_ramp_time = parameters->detection_flux_ramp_time;
	updated.detection_flux_settle_time = parameters->detection_flux_settle_time;
	updated.detection_flux_measure_time =
			parameters->detection_flux_measure_time;
	updated.detection_flux_min_speed = parameters->detection_flux_min_speed;
	updated.detection_max_flux_linkage =
			parameters->detection_max_flux_linkage;
	updated.detection_hall_current = parameters->detection_hall_current;
	updated.detection_hall_speed = parameters->detection_hall_speed;
	updated.detection_hall_rotations = parameters->detection_hall_rotations;
	updated.detection_hall_min_samples =
			parameters->detection_hall_min_samples;
	updated.detection_hall_timeout = parameters->detection_hall_timeout;
	updated.detection_encoder_current = parameters->detection_encoder_current;
	updated.detection_encoder_speed = parameters->detection_encoder_speed;
	updated.detection_encoder_settle_time =
			parameters->detection_encoder_settle_time;
	updated.detection_encoder_electrical_rotations =
			parameters->detection_encoder_electrical_rotations;
	updated.detection_encoder_min_motion =
			parameters->detection_encoder_min_motion;
	updated.detection_encoder_max_pole_pairs =
			parameters->detection_encoder_max_pole_pairs;
	updated.detection_encoder_timeout = parameters->detection_encoder_timeout;
	*config = updated;
	return true;
}
