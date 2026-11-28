#ifndef SOULDE_FOC_TYPES_H
#define SOULDE_FOC_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#define ENCODER_CORRECTION_TABLE_SIZE 64U

typedef struct {
	bool calibrated;
	bool inverted;
	float offset;
	float correction[ENCODER_CORRECTION_TABLE_SIZE];
} encoder_calibration_t;

typedef struct {
	bool enabled;
	uint16_t rotor_teeth;
	uint16_t vernier_teeth;
	float phase_error_limit;
	float ambiguity_margin;
	encoder_calibration_t encoder_a;
	encoder_calibration_t encoder_b;
} dual_encoder_config_t;

typedef enum {
	CAN_BAUD_RATE_125K = 125000,
	CAN_BAUD_RATE_250K = 250000,
	CAN_BAUD_RATE_500K = 500000,
	CAN_BAUD_RATE_1M = 1000000,
	CAN_BAUD_RATE_2M = 2000000,
	CAN_BAUD_RATE_4M = 4000000,
	CAN_BAUD_RATE_5M = 5000000,
	CAN_BAUD_RATE_8M = 8000000
} can_baud_rate_t;

typedef struct {
	uint8_t node_id;
	can_baud_rate_t nominal_baud_rate;
	bool fd_enabled;
	can_baud_rate_t data_baud_rate;
	bool bit_rate_switch;
} can_config_t;

typedef enum {
	DECOUPLING_DISABLED = 0,
	DECOUPLING_CROSS,
	DECOUPLING_BEMF,
	DECOUPLING_CROSS_BEMF
} decoupling_mode_t;

typedef enum {
	MTPA_DISABLED = 0,
	MTPA_IQ_TARGET,
	MTPA_IQ_MEASURED
} mtpa_mode_t;

typedef enum {
	ANGLE_SOURCE_EXTERNAL = 0,
	ANGLE_SOURCE_SENSORLESS,
	ANGLE_SOURCE_ENCODER,
	ANGLE_SOURCE_HALL,
	ANGLE_SOURCE_HFI
} angle_source_t;

typedef enum {
	OBSERVER_ORTEGA_ORIGINAL = 0,
	OBSERVER_MXLEMMING,
	OBSERVER_ORTEGA_LAMBDA_COMP,
	OBSERVER_MXLEMMING_LAMBDA_COMP,
	OBSERVER_MXV,
	OBSERVER_MXV_LAMBDA_COMP,
	OBSERVER_MXV_LAMBDA_COMP_LIN
} observer_type_t;

typedef enum { HFI_MODE_V3 = 0, HFI_MODE_V5 } hfi_mode_t;
typedef enum {
	HFI_AMBIGUITY_SIX_VECTOR = 0,
	HFI_AMBIGUITY_D_SINGLE_PULSE,
	HFI_AMBIGUITY_D_DOUBLE_PULSE
} hfi_ambiguity_t;

typedef enum {
	RUN_STATE_OFF = 0,
	RUN_STATE_RUNNING
} run_state_t;

typedef enum {
	MOTOR_UNINITIALIZED = 0,
	MOTOR_CALIBRATING_OFFSETS,
	MOTOR_DISABLED,
	MOTOR_STARTING,
	MOTOR_ENABLED,
	MOTOR_STOPPING,
	MOTOR_DETECTING,
	MOTOR_BOOT,
	MOTOR_FAULT_LATCHED
} motor_state_t;

typedef enum {
	START_NONE = 0,
	START_SENSOR_CHECK,
	START_ENCODER_INDEX_SEARCH,
	START_ALIGN,
	START_OPENLOOP_RAMP,
	START_OBSERVER_VALIDATE,
	START_OBSERVER_BLEND,
	START_SENSOR_READY
} start_state_t;

typedef enum {
	HFI_START_OFF = 0,
	HFI_START_PRECHECK,
	HFI_START_SETTLE,
	HFI_START_SCAN,
	HFI_START_RESOLVE_POLARITY,
	HFI_START_VALIDATE,
	HFI_START_TRACK,
	HFI_START_BLEND_TO_OBSERVER,
	HFI_START_OBSERVER,
	HFI_START_BLEND_TO_HFI,
	HFI_START_FAILED
} hfi_start_state_t;

typedef enum {
	DETECT_OFF = 0,
	DETECT_PRECHECK,
	DETECT_RESISTANCE_SETTLE,
	DETECT_RESISTANCE_MEASURE,
	DETECT_INDUCTANCE,
	DETECT_SALIENCY,
	DETECT_FLUX_LINKAGE,
	DETECT_HALL_TABLE,
	DETECT_ENCODER,
	DETECT_VALIDATE,
	DETECT_PERSIST,
	DETECT_COMPLETE,
	DETECT_CANCELLED,
	DETECT_FAILED
} detection_state_t;

typedef enum {
	DETECT_PARAMETER_NONE = 0,
	DETECT_PARAMETER_RESISTANCE = 1U << 0,
	DETECT_PARAMETER_INDUCTANCE = 1U << 1,
	DETECT_PARAMETER_FLUX_LINKAGE = 1U << 2,
	DETECT_PARAMETER_HALL_TABLE = 1U << 3,
	DETECT_PARAMETER_ENCODER = 1U << 4
} detection_parameter_t;

typedef enum {
	MOTOR_EVENT_NONE = 0,
	MOTOR_EVENT_ENABLE = 1U << 0,
	MOTOR_EVENT_DISABLE = 1U << 1,
	MOTOR_EVENT_BOOT = 1U << 2,
	MOTOR_EVENT_DETECT = 1U << 3,
	MOTOR_EVENT_CANCEL = 1U << 4
} motor_event_t;

typedef enum {
	CONTROL_MODE_NONE = 0,
	CONTROL_MODE_CURRENT,
	CONTROL_MODE_BRAKE,
	CONTROL_MODE_SPEED,
	CONTROL_MODE_POSITION,
	CONTROL_MODE_MIT,
	CONTROL_MODE_HANDBRAKE,
	CONTROL_MODE_OPENLOOP,
	CONTROL_MODE_OPENLOOP_PHASE
} control_mode_t;

typedef enum {
	FAULT_NONE = 0,
	FAULT_UNDER_VOLTAGE,
	FAULT_OVER_VOLTAGE,
	FAULT_MOTOR_OVER_CURRENT,
	FAULT_INVALID_MEASUREMENT,
	FAULT_BOOT_REQUEST,
	FAULT_ENCODER_INVALID,
	FAULT_HALL_INVALID,
	FAULT_SENSORLESS_START,
	FAULT_HFI_PRECHECK,
	FAULT_HFI_SETTLE_TIMEOUT,
	FAULT_HFI_NO_RESPONSE,
	FAULT_DETECTION_FAILED,
	FAULT_DETECTION_PERSIST
} fault_code_t;

typedef enum {
	CURRENT_PAIR_AB = 0,
	CURRENT_PAIR_AC,
	CURRENT_PAIR_BC
} current_pair_t;

typedef struct {
	float adc1_a;
	float adc1_b;
	float adc2_b;
	float adc2_c;
} current_offsets_t;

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
} foc_config_t;

typedef struct {
	current_offsets_t current_offsets;
	float phase_current[3];
	float i_alpha;
	float i_beta;
	float phase;
	float phase_sin;
	float phase_cos;
	float id_command;
	float iq_command;
	float torque_command;
	float id_set;
	float iq_set;
	float id;
	float iq;
	float id_filter;
	float iq_filter;
	float mtpa_current;
	float field_weakening_current;
	float voltage_utilization;
	float vd_int;
	float vq_int;
	float vd;
	float vq;
	float mod_d;
	float mod_q;
	float mod_q_filter;
	float duty_abs_filtered;
	float mod_alpha;
	float mod_beta;
	float bus_voltage;
	float electrical_speed;
	float speed_set;
	float position;
	bool mechanical_position_valid;
	bool mechanical_position_initialized;
	float mechanical_position_previous;
	float mechanical_position_accumulated;
	float output_position;
	float output_velocity;
	float output_torque;
	float position_set;
	float mit_position_set;
	float mit_velocity_set;
	float mit_feedforward_torque;
	float speed_integral;
	float position_integral;
	float position_error_previous;
	bool position_error_initialized;
	float openloop_phase;
	float openloop_speed;
	float observer_flux_alpha;
	float observer_flux_beta;
	float observer_phase;
	float observer_pll_phase;
	float observer_pll_speed;
	float observer_i_alpha_previous;
	float observer_i_beta_previous;
	float observer_lambda;
	float sensor_phase;
	bool encoder_index_found;
	float sensor_invalid_time;
	float sensor_observer_valid_time;
	bool sensor_observer_ready;
	bool sensor_observer_active;
	float hall_phase;
	float hall_edge_time;
	float hall_edge_interval;
	int8_t hall_previous_sector;
	uint16_t hall_invalid_transitions;
	float hfi_angle;
	float hfi_response[32];
	float hfi_previous_current;
	float hfi_injection_angle;
	uint8_t hfi_index;
	uint16_t hfi_cycles;
	bool hfi_last_injection_valid;
	bool hfi_last_injection_negative;
	bool hfi_ready;
	float hfi_axis_sin;
	float hfi_axis_cos;
	float hfi_last_q_sign;
	float current_abs;
	float current_limit;
	float v_alpha;
	float v_beta;
	float mod_alpha_measured;
	float mod_beta_measured;
	uint32_t duty[3];
	uint8_t svm_sector;
	current_pair_t current_pair;
} foc_state_data_t;

typedef struct {
	uint32_t requested_fields;
	uint32_t valid_fields;
	float motor_resistance;
	float motor_ld;
	float motor_lq;
	float motor_flux_linkage;
	int8_t hall_table[8];
	uint16_t motor_pole_pairs;
	bool encoder_inverted;
	float encoder_electrical_offset;
	bool success;
} detection_result_t;

typedef struct {
	motor_state_t state;
	start_state_t start_state;
	hfi_start_state_t hfi_start_state;
	detection_state_t detection_state;
	float state_time;
	float current_off_time;
	float start_id_target;
	float start_iq_target;
	float start_phase;
	float start_speed;
	float start_direction;
	float start_state_time;
	float observer_valid_time;
	float observer_blend;
	float hfi_state_time;
	float hfi_valid_time;
	float hfi_switch_time;
	float hfi_observer_blend;
	float detection_state_time;
	float detection_sum;
	float detection_sum_secondary;
	float detection_previous_current;
	uint32_t detection_samples;
	uint32_t detection_samples_secondary;
	uint16_t detection_cycles;
	uint8_t detection_axis;
	bool detection_step_high;
	float detection_hall_sin[8];
	float detection_hall_cos[8];
	uint16_t detection_hall_samples[8];
	float detection_previous_position;
	float detection_position_delta;
	detection_result_t detection_result;
	float offset_tracking_time;
	current_pair_t offset_tracking_pair;
	bool offset_tracking_initialized;
	uint16_t sensor_valid_samples;
	uint8_t hall_state;
	uint32_t pending_events;
	uint32_t boot_magic;
} motor_manager_t;

typedef struct {
	foc_config_t config;
	foc_state_data_t state;
	run_state_t run_state;
	control_mode_t control_mode;
	bool initialized;
	fault_code_t fault;
	motor_manager_t manager;
} foc_t;

#endif
