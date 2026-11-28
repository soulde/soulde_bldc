#ifndef SOULDE_FOC_HOST_PARAMETERS_H
#define SOULDE_FOC_HOST_PARAMETERS_H

#include <stdbool.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Parameters intended for host configuration and persistent storage. */
typedef struct {
	float current_kp;
	float current_ki;
	float current_filter_const;
	float motor_ld;
	float motor_lq;
	float motor_flux_linkage;
	decoupling_mode_t decoupling_mode;
	mtpa_mode_t mtpa_mode;
	bool field_weakening_enabled;
	float field_weakening_max_current;
	float field_weakening_duty_start;
	float field_weakening_ramp_time;
	float field_weakening_q_current_factor;
	float field_weakening_backoff;
	float max_current;
	float max_duty;
	float overmod_factor;
	float vd_max_fraction;
	float min_bus_voltage;
	float max_bus_voltage;
	float absolute_max_motor_current;
	float speed_kp;
	float speed_ki;
	float speed_integral_max;
	float position_kp;
	float position_ki;
	float position_kd;
	float position_integral_max;
	float mit_position_kp;
	float mit_velocity_kd;
	angle_source_t angle_source;
	float motor_resistance;
	float observer_gain;
	observer_type_t observer_type;
	float observer_pll_kp;
	float observer_pll_ki;
	float sensorless_transition_speed;
	uint16_t motor_pole_pairs;
	float gear_ratio;
	can_config_t can;
	dual_encoder_config_t dual_encoder;
	bool encoder_inverted;
	float encoder_electrical_offset;
	bool encoder_index_required;
	float encoder_index_search_current;
	float encoder_index_search_speed;
	float encoder_index_search_timeout;
	float encoder_loss_timeout;
	int8_t hall_table[8];
	float hall_interpolation_speed;
	float hall_transition_timeout;
	uint16_t hall_invalid_transition_limit;
	float sensor_observer_validation_time;
	float sensor_observer_max_phase_error;
	float hfi_voltage;
	hfi_mode_t hfi_mode;
	hfi_ambiguity_t hfi_ambiguity;
	uint8_t hfi_samples;
	float hfi_gain;
	float hfi_max_error;
	float hfi_current_hysteresis;
	float stop_current_ramp;
	float stop_current_threshold;
	float current_off_delay;
	float offset_tracking_rate;
	float offset_tracking_interval;
	float offset_tracking_max_error;
	float sensor_start_timeout;
	uint16_t sensor_start_samples;
	float sensorless_align_current;
	float sensorless_align_time;
	float sensorless_start_current;
	float sensorless_start_speed;
	float sensorless_ramp_time;
	float observer_validate_time;
	float observer_flux_min_ratio;
	float observer_phase_error_max;
	float observer_blend_time;
	float sensorless_start_timeout;
	float hfi_max_electrical_speed;
	uint16_t hfi_start_cycles;
	float hfi_min_saliency;
	float hfi_settle_time;
	float hfi_settle_current;
	float hfi_settle_timeout;
	float hfi_response_min;
	float hfi_validate_time;
	float hfi_start_timeout;
	float hfi_enter_speed;
	float hfi_exit_speed;
	float hfi_enter_time;
	float hfi_exit_time;
	float hfi_blend_time;
	float detection_resistance_current;
	float detection_settle_time;
	float detection_measure_time;
	float detection_min_current;
	float detection_max_resistance;
	float detection_inductance_current;
	float detection_inductance_step_time;
	float detection_min_didt;
	float detection_max_inductance;
	uint16_t detection_inductance_cycles;
	float detection_flux_current;
	float detection_flux_speed;
	float detection_flux_ramp_time;
	float detection_flux_settle_time;
	float detection_flux_measure_time;
	float detection_flux_min_speed;
	float detection_max_flux_linkage;
	float detection_hall_current;
	float detection_hall_speed;
	uint16_t detection_hall_rotations;
	uint16_t detection_hall_min_samples;
	float detection_hall_timeout;
	float detection_encoder_current;
	float detection_encoder_speed;
	float detection_encoder_settle_time;
	uint16_t detection_encoder_electrical_rotations;
	float detection_encoder_min_motion;
	uint16_t detection_encoder_max_pole_pairs;
	float detection_encoder_timeout;
} host_parameters_t;

void host_parameters_default(host_parameters_t *parameters);
bool host_parameters_validate(const host_parameters_t *parameters);
bool apply_host_parameters(foc_config_t *config,
		const host_parameters_t *parameters);

#ifdef __cplusplus
}
#endif

#endif
