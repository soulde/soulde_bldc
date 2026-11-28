#include "soulde_foc/foc.h"
#include "soulde_foc/app.h"
#include "soulde_foc/platform.h"
#include "soulde_foc/encoder.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define TWO_PI 6.28318530718f

static float test_raw[2];
static float test_bus_voltage;
static float test_phase;
static float test_speed;
static float test_position;
static float test_secondary_position;
static uint32_t test_duty[3];
static uint32_t test_pwm_period;
static bool test_pwm_enabled;
static current_pair_t test_configured_pair;
static bool test_calibrating;
static bool test_calibration_allowed = true;
static bool test_calibration_result;
static fault_code_t test_notified_fault;
static bool test_hall_valid;
static uint8_t test_hall_state;
static bool test_encoder_index_found;
static uint32_t test_boot_magic;
static bool test_boot_write_result;
static bool test_reset_called;
static bool test_persist_result;
static detection_result_t test_persisted_detection;

bool read_current_samples_raw(float raw[2]) {
	if (test_calibrating) {
		if (test_configured_pair == CURRENT_PAIR_AB) {
			raw[0] = 1000.0f;
			raw[1] = 1020.0f;
		} else if (test_configured_pair == CURRENT_PAIR_BC) {
			raw[0] = 1010.0f;
			raw[1] = 1030.0f;
		} else {
			return false;
		}
		return true;
	}
	raw[0] = test_raw[0];
	raw[1] = test_raw[1];
	return true;
}

void configure_current_sample_pair(current_pair_t pair) {
	test_configured_pair = pair;
}

bool begin_current_offset_calibration(void) {
	test_calibrating = test_calibration_allowed;
	return test_calibrating;
}

void end_current_offset_calibration(bool success) {
	test_calibration_result = success;
	test_calibrating = false;
}

void delay_microseconds(uint32_t microseconds) {
	(void)microseconds;
}

float read_bus_voltage(void) {
	return test_bus_voltage;
}

float read_electrical_phase(void) {
	return test_phase;
}

float read_electrical_speed(void) {
	return test_speed;
}

float read_position(void) {
	return test_position;
}

float read_secondary_position(void) {
	return test_secondary_position;
}

bool read_encoder_index_found(void) {
	return test_encoder_index_found;
}

bool read_hall_state(uint8_t *state) {
	if (!test_hall_valid) {
		return false;
	}
	*state = test_hall_state;
	return true;
}

void write_pwm_duty(const uint32_t duty[3], uint32_t period) {
	test_pwm_period = period;
	test_duty[0] = duty[0];
	test_duty[1] = duty[1];
	test_duty[2] = duty[2];
}

void set_pwm_enabled(bool enable) {
	test_pwm_enabled = enable;
}

void notify_fault(fault_code_t fault) {
	test_notified_fault = fault;
}

bool write_boot_magic(uint32_t magic) {
	test_boot_magic = magic;
	return test_boot_write_result;
}

void system_reset(void) {
	test_reset_called = true;
}

bool persist_detected_parameters(const detection_result_t *result) {
	if (result != NULL) {
		test_persisted_detection = *result;
	}
	return test_persist_result;
}

static bool near(float a, float b) {
	return fabsf(a - b) < 1.0e-4f;
}

static void process_start(foc_t *foc) {
	motor_process(foc, 0.001f);
	motor_process(foc, 0.001f);
}

static void process_stop(foc_t *foc) {
	// The host test has no PWM-triggered ADC loop while the slow task runs.
	// Model the measured current decay that the real ISR would publish.
	foc->state.current_abs = 0.0f;
	for (uint32_t i = 0U; i < 200U; i++) {
		if (test_configured_pair == CURRENT_PAIR_AB) {
			test_raw[0] = 1000.0f;
			test_raw[1] = 1020.0f;
		} else if (test_configured_pair == CURRENT_PAIR_BC) {
			test_raw[0] = 1010.0f;
			test_raw[1] = 1030.0f;
		}
		motor_process(foc, 0.001f);
	}
}

int main(void) {
	can_frame_t can_frame = {0};
	can_frame.id = 7U | ((uint32_t)CAN_COMMAND_SET_CURRENT << 6U);
	can_frame.id_format = CAN_ID_STANDARD;
	can_frame.frame_format = CAN_FRAME_CLASSIC;
	can_frame.data_length = 4U;
	can_frame.data[0] = 0x12U;
	can_packet_t can_packet;
	assert(can_unpack_frame(&can_frame, 7U, &can_packet));
	assert(can_packet.command == CAN_COMMAND_SET_CURRENT);
	assert(can_packet.destination_id == 7U);
	assert(!can_packet.broadcast);
	assert(can_packet.payload_length == 4U);
	assert(can_packet.payload[0] == 0x12U);
	assert(!can_unpack_frame(&can_frame, 8U, &can_packet));
	can_frame.id = CAN_BROADCAST_NODE_ID |
			((uint32_t)CAN_COMMAND_PING << 6U);
	can_frame.frame_format = CAN_FRAME_FD;
	can_frame.bit_rate_switch = true;
	can_frame.data_length = 64U;
	assert(can_unpack_frame(&can_frame, 8U, &can_packet));
	assert(can_packet.broadcast);
	assert(can_packet.fd_frame);
	assert(can_packet.bit_rate_switch);
	can_frame.id |= 1U << 11U;
	assert(!can_unpack_frame(&can_frame, 8U, &can_packet));
	can_frame.id &= 0x7FFU;
	can_frame.frame_format = CAN_FRAME_CLASSIC;
	assert(!can_unpack_frame(&can_frame, 8U, &can_packet));

	encoder_calibration_t calibration = {0};
	calibration.calibrated = true;
	calibration.correction[0] = 0.1f;
	calibration.correction[1] = 0.2f;
	assert(near(correct_encoder_position(&calibration, 0.0f), 0.1f));
	assert(near(correct_encoder_position(&calibration,
			TWO_PI / (2.0f * ENCODER_CORRECTION_TABLE_SIZE)), 0.15f +
			TWO_PI / (2.0f * ENCODER_CORRECTION_TABLE_SIZE)));

	dual_encoder_config_t dual = {0};
	dual.enabled = true;
	dual.rotor_teeth = 47U;
	dual.vernier_teeth = 48U;
	dual.phase_error_limit = 0.02f;
	dual.ambiguity_margin = 0.05f;
	float absolute_position = 0.0f;
	float input_position = 10.25f * TWO_PI;
	float encoder_a = fmodf(input_position, TWO_PI);
	float encoder_b = fmodf(input_position * 47.0f / 48.0f, TWO_PI);
	assert(decode_absolute_position(&dual, encoder_a, encoder_b,
			&absolute_position));
	assert(near(absolute_position, input_position));
	assert(!decode_absolute_position(&dual, encoder_a, encoder_b + 0.04f,
			&absolute_position));
	dual_encoder_config_t invalid_dual = dual;
	invalid_dual.rotor_teeth = 0U;
	assert(!dual_encoder_config_valid(&invalid_dual));
	assert(!decode_absolute_position(&invalid_dual, encoder_a, encoder_b,
			&absolute_position));
	invalid_dual = dual;
	invalid_dual.encoder_a.calibrated = true;
	invalid_dual.encoder_a.correction[0] = NAN;
	assert(!dual_encoder_config_valid(&invalid_dual));
	assert(!decode_absolute_position(&dual, encoder_a, encoder_b, NULL));

	uint32_t pair_duty[3] = {900U, 700U, 100U};
	assert(select_current_pair(pair_duty) == CURRENT_PAIR_AB);
	pair_duty[0] = 100U;
	pair_duty[1] = 900U;
	pair_duty[2] = 700U;
	assert(select_current_pair(pair_duty) == CURRENT_PAIR_BC);
	pair_duty[0] = 900U;
	pair_duty[1] = 100U;
	pair_duty[2] = 700U;
	assert(select_current_pair(pair_duty) == CURRENT_PAIR_AC);

	current_offsets_t conversion_offsets = {
		.adc1_a = 1000.0f,
		.adc1_b = 1010.0f,
		.adc2_b = 1020.0f,
		.adc2_c = 1030.0f
	};
	float converted[3];
	float raw_ab[2] = {1010.0f, 1015.0f};
	assert(convert_current_samples(&conversion_offsets, CURRENT_PAIR_AB,
			raw_ab, converted));
	assert(near(converted[0], 10.0f * CURRENT_SCALE));
	assert(near(converted[1], -5.0f * CURRENT_SCALE));
	assert(near(converted[2], -5.0f * CURRENT_SCALE));
	float raw_ac[2] = {1010.0f, 1025.0f};
	assert(convert_current_samples(&conversion_offsets, CURRENT_PAIR_AC,
			raw_ac, converted));
	assert(near(converted[0], 10.0f * CURRENT_SCALE));
	assert(near(converted[2], -5.0f * CURRENT_SCALE));
	assert(near(converted[1], -5.0f * CURRENT_SCALE));
	float raw_bc[2] = {1020.0f, 1025.0f};
	assert(convert_current_samples(&conversion_offsets, CURRENT_PAIR_BC,
			raw_bc, converted));
	assert(near(converted[1], 10.0f * CURRENT_SCALE));
	assert(near(converted[2], -5.0f * CURRENT_SCALE));
	assert(near(converted[0], -5.0f * CURRENT_SCALE));

	uint32_t svm_duty[3];
	uint8_t svm_sector;
	space_vector_modulation(0.2f, 0.0f, 0.95f, 1000U,
			svm_duty, &svm_sector);
	assert(svm_sector == 1U);
	assert(svm_duty[0] == 600U);
	assert(svm_duty[1] == 400U);
	assert(svm_duty[2] == 400U);
	space_vector_modulation(1.0f, 0.0f, 0.95f, 1000U,
			svm_duty, &svm_sector);
	assert(svm_duty[0] == 975U);
	assert(svm_duty[1] == 0U);
	assert(svm_duty[2] == 0U);

	foc_t voltage_foc = {0};
	foc_default_config(&voltage_foc.config);
	voltage_foc.state.bus_voltage = 48.0f;
	voltage_foc.state.mod_alpha = 0.3f;
	voltage_foc.state.mod_beta = 0.1f;
	voltage_foc.state.phase_cos = 1.0f;
	voltage_foc.state.id_filter = 1.0f;
	reconstruct_phase_voltage(&voltage_foc, 0.00005f);
	assert(near(voltage_foc.state.mod_alpha_measured, 0.28666666f));
	assert(near(voltage_foc.state.mod_beta_measured, 0.1f));
	assert(near(voltage_foc.state.v_alpha, 9.173333f));
	assert(near(voltage_foc.state.v_beta, 3.2f));

	foc_t estimator_foc = {0};
	foc_default_config(&estimator_foc.config);
	estimator_foc.config.angle_source = ANGLE_SOURCE_ENCODER;
	estimator_foc.config.motor_pole_pairs = 7U;
	estimator_foc.config.encoder_electrical_offset = 0.1f;
	estimator_foc.state.observer_flux_alpha =
			estimator_foc.config.motor_flux_linkage;
	test_position = 0.2f;
	assert(update_rotor_estimation(&estimator_foc, 0.00005f));
	assert(near(estimator_foc.state.phase, 1.5f));

	estimator_foc.config.angle_source = ANGLE_SOURCE_HALL;
	estimator_foc.state.observer_pll_speed = 0.0f;
	estimator_foc.state.hall_previous_sector = -1;
	test_hall_valid = true;
	test_hall_state = 5U;
	assert(update_rotor_estimation(&estimator_foc, 0.00005f));
	assert(near(estimator_foc.state.phase, 1.04719755f));
	test_hall_state = 1U;
	estimator_foc.state.observer_pll_speed = -100.0f;
	assert(update_rotor_estimation(&estimator_foc, 0.01f));
	assert(estimator_foc.state.hall_edge_interval < 0.0f);
	assert(!near(estimator_foc.state.phase, 1.04719755f));
	test_hall_valid = false;
	estimator_foc.state.sensor_observer_ready = true;
	estimator_foc.state.observer_flux_alpha =
			estimator_foc.config.motor_flux_linkage;
	assert(update_rotor_estimation(&estimator_foc, 0.001f));
	assert(estimator_foc.state.sensor_observer_active);

	estimator_foc.config.angle_source = ANGLE_SOURCE_ENCODER;
	estimator_foc.config.encoder_index_required = true;
	estimator_foc.state.sensor_observer_ready = true;
	test_encoder_index_found = false;
	test_position = NAN;
	assert(update_rotor_estimation(&estimator_foc, 0.001f));
	assert(estimator_foc.state.sensor_observer_active);
	test_encoder_index_found = true;
	test_position = 0.2f;
	assert(update_rotor_estimation(&estimator_foc, 0.001f));
	assert(!estimator_foc.state.sensor_observer_active);

	foc_t hall_fault_foc = {0};
	foc_default_config(&hall_fault_foc.config);
	hall_fault_foc.config.angle_source = ANGLE_SOURCE_HALL;
	hall_fault_foc.config.hall_invalid_transition_limit = 1U;
	hall_fault_foc.state.observer_lambda =
			hall_fault_foc.config.motor_flux_linkage;
	hall_fault_foc.state.hall_previous_sector = 0;
	test_hall_valid = true;
	test_hall_state = 2U;
	assert(!update_rotor_estimation(&hall_fault_foc, 0.001f));
	assert(hall_fault_foc.fault == FAULT_HALL_INVALID);
	test_hall_valid = false;

	estimator_foc.config.angle_source = ANGLE_SOURCE_SENSORLESS;
	estimator_foc.state.v_beta = 1.0f;
	assert(update_rotor_estimation(&estimator_foc, 0.00005f));
	assert(isfinite(estimator_foc.state.observer_phase));

	foc_t output_foc = {0};
	foc_default_config(&output_foc.config);
	output_foc.config.gear_ratio = 10.0f;
	output_foc.state.electrical_speed = 70.0f;
	output_foc.state.position = 6.2f;
	output_foc.state.mechanical_position_valid = true;
	output_foc.state.iq = 2.0f;
	update_output_state(&output_foc, 0.001f);
	assert(near(output_foc.state.output_velocity, 1.0f));
	assert(near(output_foc.state.output_position, 0.62f));
	assert(near(output_foc.state.output_torque,
			1.5f * 7.0f * output_foc.config.motor_flux_linkage * 2.0f * 10.0f));
	output_foc.state.position = 0.1f;
	update_output_state(&output_foc, 0.001f);
	assert(near(output_foc.state.output_position,
			(6.2f + 0.1f - 6.2f + 6.28318530718f) / 10.0f));

	estimator_foc.config.angle_source = ANGLE_SOURCE_HFI;
	estimator_foc.manager.state = MOTOR_ENABLED;
	estimator_foc.manager.hfi_start_state = HFI_START_TRACK;
	estimator_foc.state.bus_voltage = 48.0f;
	estimator_foc.state.mod_alpha = 0.0f;
	estimator_foc.state.mod_beta = 0.0f;
	apply_hfi_injection(&estimator_foc);
	assert(estimator_foc.state.mod_alpha > 0.0f);
	estimator_foc.state.mod_alpha = 0.0f;
	estimator_foc.state.mod_beta = 0.0f;
	apply_hfi_injection(&estimator_foc);
	assert(estimator_foc.state.mod_alpha < 0.0f);

	foc_config_t config;
	foc_default_config(&config);
	host_parameters_t parameters;
	host_parameters_default(&parameters);
	parameters.current_kp = 0.1f;
	parameters.current_ki = 10.0f;
	parameters.max_current = 30.0f;
	parameters.mit_position_kp = 0.2f;
	parameters.mit_velocity_kd = 0.003f;
	parameters.gear_ratio = 5.0f;
	parameters.can.node_id = 7U;
	parameters.can.fd_enabled = true;
	parameters.can.data_baud_rate = CAN_BAUD_RATE_4M;
	parameters.can.bit_rate_switch = true;
	parameters.dual_encoder.enabled = true;
	parameters.dual_encoder.rotor_teeth = 47U;
	parameters.dual_encoder.vernier_teeth = 48U;
	parameters.dual_encoder.encoder_a.calibrated = true;
	parameters.dual_encoder.encoder_a.correction[3] = 0.03f;
	assert(apply_host_parameters(&config, &parameters));
	assert(near(config.mit_position_kp, 0.2f));
	assert(near(config.mit_velocity_kd, 0.003f));
	assert(near(config.gear_ratio, 5.0f));
	assert(config.can.node_id == 7U);
	assert(config.can.fd_enabled);
	assert(config.can.data_baud_rate == CAN_BAUD_RATE_4M);
	assert(config.can.bit_rate_switch);
	assert(config.dual_encoder.enabled);
	assert(config.dual_encoder.rotor_teeth == 47U);
	assert(config.dual_encoder.vernier_teeth == 48U);
	assert(config.dual_encoder.encoder_a.calibrated);
	assert(near(config.dual_encoder.encoder_a.correction[3], 0.03f));
	host_parameters_t invalid_parameters = parameters;
	invalid_parameters.dual_encoder.vernier_teeth = 0U;
	assert(!host_parameters_validate(&invalid_parameters));
	assert(!apply_host_parameters(&config, &invalid_parameters));
	invalid_parameters = parameters;
	invalid_parameters.can.nominal_baud_rate = CAN_BAUD_RATE_2M;
	assert(!host_parameters_validate(&invalid_parameters));
	invalid_parameters = parameters;
	invalid_parameters.can.node_id = CAN_BROADCAST_NODE_ID;
	assert(!host_parameters_validate(&invalid_parameters));
	invalid_parameters = parameters;
	invalid_parameters.can.fd_enabled = false;
	assert(!host_parameters_validate(&invalid_parameters));

	foc_config_t startup_config;
	foc_default_config(&startup_config);
	startup_config.angle_source = ANGLE_SOURCE_ENCODER;
	startup_config.gear_ratio = 16.0f;
	startup_config.dual_encoder = dual;
	test_position = encoder_a;
	test_secondary_position = encoder_b;
	foc_t startup_foc;
	assert(foc_init(&startup_foc, &startup_config));
	assert(startup_foc.state.mechanical_position_initialized);
	assert(near(startup_foc.state.mechanical_position_accumulated,
			input_position));
	assert(near(startup_foc.state.mechanical_position_previous, encoder_a));
	test_position = encoder_a + 0.1f;
	assert(update_rotor_estimation(&startup_foc, 0.001f));
	update_output_state(&startup_foc, 0.001f);
	assert(near(startup_foc.state.mechanical_position_accumulated,
			input_position + 0.1f));
	assert(near(startup_foc.state.output_position,
			(input_position + 0.1f) / 16.0f));
	foc_config_t invalid_startup_config = startup_config;
	invalid_startup_config.dual_encoder.phase_error_limit = NAN;
	assert(!foc_init(&startup_foc, &invalid_startup_config));
	config.dual_encoder.enabled = false;
	parameters.max_duty = 2.0f;
	assert(!apply_host_parameters(&config, &parameters));
	assert(near(config.max_duty, 0.95f));
	assert(near(config.vd_max_fraction, 0.98f));

	foc_t reference_foc = {0};
	foc_default_config(&reference_foc.config);
	reference_foc.manager.state = MOTOR_ENABLED;
	reference_foc.control_mode = CONTROL_MODE_CURRENT;
	reference_foc.state.iq_command = 30.0f;
	reference_foc.state.bus_voltage = 48.0f;
	reference_foc.config.motor_ld = 10.0e-6f;
	reference_foc.config.motor_lq = 30.0e-6f;
	reference_foc.config.mtpa_mode = MTPA_IQ_TARGET;
	update_current_reference(&reference_foc, 0.001f);
	float saliency = reference_foc.config.motor_lq -
			reference_foc.config.motor_ld;
	float expected_mtpa = (reference_foc.config.motor_flux_linkage -
			sqrtf(reference_foc.config.motor_flux_linkage *
			reference_foc.config.motor_flux_linkage + 8.0f * saliency *
			saliency * 30.0f * 30.0f)) / (4.0f * saliency);
	assert(near(reference_foc.state.mtpa_current, expected_mtpa));
	assert(near(reference_foc.state.id_set, expected_mtpa));
	assert(near(hypotf(reference_foc.state.id_set,
			reference_foc.state.iq_set), 30.0f));
	float mtpa_iq = reference_foc.state.iq_set;
	update_current_reference(&reference_foc, 0.001f);
	assert(near(reference_foc.state.mtpa_current, expected_mtpa));
	assert(near(reference_foc.state.iq_set, mtpa_iq));

	reference_foc.config.mtpa_mode = MTPA_DISABLED;
	reference_foc.config.field_weakening_enabled = true;
	reference_foc.config.field_weakening_max_current = 20.0f;
	reference_foc.config.field_weakening_duty_start = 0.8f;
	reference_foc.config.field_weakening_ramp_time = 0.0f;
	reference_foc.state.duty_abs_filtered = 0.9f;
	reference_foc.state.mod_q_filter = 0.5f;
	update_current_reference(&reference_foc, 0.01f);
	assert(reference_foc.state.voltage_utilization > 0.9f);
	assert(reference_foc.state.field_weakening_current > 0.0f);
	assert(reference_foc.state.id_set < 0.0f);
	reference_foc.state.duty_abs_filtered = 0.0f;
	update_current_reference(&reference_foc, 0.01f);
	assert(near(reference_foc.state.field_weakening_current, 0.0f));
	assert(near(reference_foc.state.id_set, 0.0f));
	reference_foc.control_mode = CONTROL_MODE_OPENLOOP;
	reference_foc.state.id_set = 3.0f;
	update_current_reference(&reference_foc, 0.01f);
	assert(near(reference_foc.state.id_set, 3.0f));

	foc_config_t tracking_config = config;
	tracking_config.offset_tracking_rate = 10.0f;
	tracking_config.offset_tracking_interval = 0.002f;
	foc_t tracking_foc;
	assert(foc_init(&tracking_foc, &tracking_config));
	motor_process(&tracking_foc, 0.001f);
	test_raw[0] = 1002.0f;
	test_raw[1] = 1022.0f;
	motor_process(&tracking_foc, 0.001f);
	motor_process(&tracking_foc, 0.001f);
	assert(near(tracking_foc.state.current_offsets.adc1_a, 1000.04f));
	assert(near(tracking_foc.state.current_offsets.adc2_b, 1020.04f));
	test_raw[0] = 1013.0f;
	test_raw[1] = 1033.0f;
	motor_process(&tracking_foc, 0.001f);
	motor_process(&tracking_foc, 0.001f);
	assert(near(tracking_foc.state.current_offsets.adc1_b, 1010.06f));
	assert(near(tracking_foc.state.current_offsets.adc2_c, 1030.06f));
	test_raw[0] = 1200.0f;
	test_raw[1] = 1200.0f;
	motor_process(&tracking_foc, 0.001f);
	motor_process(&tracking_foc, 0.001f);
	assert(near(tracking_foc.state.current_offsets.adc1_a, 1000.04f));

	foc_config_t index_config = config;
	index_config.angle_source = ANGLE_SOURCE_ENCODER;
	index_config.encoder_index_required = true;
	index_config.sensor_start_samples = 1U;
	foc_t index_foc;
	test_encoder_index_found = false;
	test_position = 0.0f;
	assert(foc_init(&index_foc, &index_config));
	set_current(&index_foc, 5.0f);
	motor_process(&index_foc, 0.001f);
	motor_process(&index_foc, 0.001f);
	assert(index_foc.manager.start_state == START_ENCODER_INDEX_SEARCH);
	assert(index_foc.state.iq_set > 0.0f);
	float search_phase = index_foc.manager.start_phase;
	motor_process(&index_foc, 0.001f);
	assert(index_foc.manager.start_phase != search_phase);
	test_encoder_index_found = true;
	motor_process(&index_foc, 0.001f);
	assert(get_motor_state(&index_foc) == MOTOR_ENABLED);
	stop_motor(&index_foc);
	process_stop(&index_foc);

	foc_t foc;
	assert(foc_init(&foc, &config));
	assert(foc.initialized);
	assert(get_motor_state(&foc) == MOTOR_DISABLED);
	assert(test_calibration_result);
	assert(near(foc.state.current_offsets.adc1_a, 1000.0f));
	assert(near(foc.state.current_offsets.adc2_b, 1020.0f));
	assert(near(foc.state.current_offsets.adc1_b, 1010.0f));
	assert(near(foc.state.current_offsets.adc2_c, 1030.0f));
	assert(test_configured_pair == CURRENT_PAIR_AB);
	float configured_current_limit = foc.config.max_current;
	set_runtime_current_limit(&foc, 20.0f);
	assert(near(foc.state.current_limit, 20.0f));
	assert(near(foc.config.max_current, configured_current_limit));
	set_current(&foc, 30.0f);
	assert(near(foc.state.iq_set, 20.0f));
	set_runtime_current_limit(&foc, configured_current_limit);
	set_current(&foc, 10.0f);
	process_start(&foc);
	assert(get_motor_state(&foc) == MOTOR_ENABLED);

	test_raw[0] = 1010.0f;
	test_raw[1] = 1015.0f;
	test_bus_voltage = 48.0f;
	test_phase = 0.0f;
	test_speed = 100.0f;
	current_sample_isr(&foc, 0.00005f);

	assert(near(foc.state.phase_current[0], 10.0f * CURRENT_SCALE));
	assert(near(foc.state.phase_current[1], -5.0f * CURRENT_SCALE));
	assert(near(foc.state.phase_current[2], -5.0f * CURRENT_SCALE));
	assert(near(foc.state.i_alpha, 10.0f * CURRENT_SCALE));
	assert(near(foc.state.i_beta, 0.0f));
	assert(near(foc.state.id, 10.0f * CURRENT_SCALE));
	assert(near(foc.state.iq, 0.0f));
	assert(foc.state.vq > 0.0f);
	assert(test_pwm_enabled);
	assert(test_pwm_period == PWM_PERIOD_TICKS);
	assert(test_duty[0] <= PWM_PERIOD_TICKS);
	assert(test_duty[1] <= PWM_PERIOD_TICKS);
	assert(test_duty[2] <= PWM_PERIOD_TICKS);

	stop_motor(&foc);
	assert(get_motor_state(&foc) == MOTOR_ENABLED);
	motor_process(&foc, 0.001f);
	assert(get_motor_state(&foc) == MOTOR_STOPPING);
	process_stop(&foc);
	assert(get_motor_state(&foc) == MOTOR_DISABLED);
	assert(!test_pwm_enabled);
	assert(foc.initialized);
	assert(near(foc.state.current_offsets.adc1_a, 1000.0f));

	set_speed(&foc, 200.0f);
	process_start(&foc);
	foc.state.current_pair = CURRENT_PAIR_AB;
	test_speed = 100.0f;
	current_sample_isr(&foc, 0.00005f);
	assert(foc.control_mode == CONTROL_MODE_SPEED);
	assert(foc.state.iq_set > 0.5f);

	set_position(&foc, 0.5f);
	foc.state.current_pair = CURRENT_PAIR_AB;
	test_position = 0.0f;
	current_sample_isr(&foc, 0.00005f);
	assert(foc.control_mode == CONTROL_MODE_POSITION);
	assert(near(foc.state.iq_set, 5.0f));

	float test_torque_constant = 1.5f * (float)foc.config.motor_pole_pairs *
			foc.config.motor_flux_linkage;
	set_mit_control(&foc, 0.5f, 12.0f, test_torque_constant);
	foc.state.current_pair = CURRENT_PAIR_AB;
	test_position = 0.0f;
	test_speed = 70.0f;
	current_sample_isr(&foc, 0.00005f);
	assert(foc.control_mode == CONTROL_MODE_MIT);
	float expected_mit_current = (foc.config.mit_position_kp * 0.5f +
			foc.config.mit_velocity_kd * 2.0f + test_torque_constant) /
			test_torque_constant;
	assert(near(foc.state.iq_set, expected_mit_current));
	assert(near(foc.state.mit_feedforward_torque, test_torque_constant));

	set_handbrake_current(&foc, 4.0f);
	foc.state.current_pair = CURRENT_PAIR_AB;
	test_phase = 1.0f;
	current_sample_isr(&foc, 0.00005f);
	assert(foc.control_mode == CONTROL_MODE_HANDBRAKE);
	assert(near(foc.state.phase, 0.0f));
	assert(near(foc.state.iq_set, 4.0f));

	set_openloop_phase(&foc, 3.0f, 1.2f);
	foc.state.current_pair = CURRENT_PAIR_AB;
	current_sample_isr(&foc, 0.00005f);
	assert(foc.control_mode == CONTROL_MODE_OPENLOOP_PHASE);
	assert(near(foc.state.phase, 1.2f));

	set_openloop_current(&foc, 3.0f, 100.0f);
	foc.state.current_pair = CURRENT_PAIR_AB;
	current_sample_isr(&foc, 0.001f);
	assert(foc.control_mode == CONTROL_MODE_OPENLOOP);
	assert(near(foc.state.phase, 1.3f));

	stop_motor(&foc);
	process_stop(&foc);
	assert(clear_fault(&foc));
	foc.state.current_pair = CURRENT_PAIR_AB;
	configure_current_sample_pair(CURRENT_PAIR_AB);
	set_current(&foc, 10.0f);
	process_start(&foc);
	test_bus_voltage = 100.0f;
	current_sample_isr(&foc, 0.00005f);
	assert(get_fault(&foc) == FAULT_OVER_VOLTAGE);
	assert(test_notified_fault == FAULT_OVER_VOLTAGE);
	assert(!test_pwm_enabled);
	assert(foc.run_state == RUN_STATE_OFF);
	set_current(&foc, 10.0f);
	assert(foc.run_state == RUN_STATE_OFF);
	assert(!clear_fault(&foc));
	test_bus_voltage = 48.0f;
	assert(clear_fault(&foc));
	assert(get_fault(&foc) == FAULT_NONE);

	foc.state.current_pair = CURRENT_PAIR_AB;
	configure_current_sample_pair(CURRENT_PAIR_AB);
	set_current(&foc, 10.0f);
	process_start(&foc);
	test_bus_voltage = 0.0f;
	current_sample_isr(&foc, 0.00005f);
	assert(get_fault(&foc) == FAULT_UNDER_VOLTAGE);
	assert(!test_pwm_enabled);
	test_bus_voltage = 48.0f;
	assert(clear_fault(&foc));

	foc.config.absolute_max_motor_current = CURRENT_SCALE;
	foc.state.current_pair = CURRENT_PAIR_AB;
	configure_current_sample_pair(CURRENT_PAIR_AB);
	set_current(&foc, 10.0f);
	process_start(&foc);
	test_raw[0] = 1010.0f;
	test_raw[1] = 1015.0f;
	current_sample_isr(&foc, 0.00005f);
	assert(get_fault(&foc) == FAULT_MOTOR_OVER_CURRENT);
	assert(!test_pwm_enabled);

	foc_t boot_foc;
	test_calibration_allowed = true;
	assert(foc_init(&boot_foc, &config));
	test_boot_write_result = true;
	test_reset_called = false;
	assert(request_bootloader(&boot_foc, 0x424f4f54U));
	motor_process(&boot_foc, 0.001f);
	assert(get_motor_state(&boot_foc) == MOTOR_BOOT);
	motor_process(&boot_foc, 0.001f);
	assert(test_boot_magic == 0x424f4f54U);
	assert(test_reset_called);
	assert(get_fault(&boot_foc) == FAULT_BOOT_REQUEST);

	foc_config_t encoder_config = config;
	encoder_config.angle_source = ANGLE_SOURCE_ENCODER;
	encoder_config.sensor_start_samples = 3U;
	foc_t encoder_foc;
	assert(foc_init(&encoder_foc, &encoder_config));
	test_position = 0.25f;
	set_current(&encoder_foc, 6.0f);
	motor_process(&encoder_foc, 0.001f);
	assert(get_motor_state(&encoder_foc) == MOTOR_STARTING);
	assert(near(encoder_foc.state.iq_set, 0.0f));
	motor_process(&encoder_foc, 0.001f);
	motor_process(&encoder_foc, 0.001f);
	assert(get_motor_state(&encoder_foc) == MOTOR_STARTING);
	motor_process(&encoder_foc, 0.001f);
	assert(get_motor_state(&encoder_foc) == MOTOR_ENABLED);
	assert(near(encoder_foc.state.iq_set, 6.0f));

	foc_config_t hall_config = config;
	hall_config.angle_source = ANGLE_SOURCE_HALL;
	hall_config.sensor_start_samples = 3U;
	foc_t hall_foc;
	assert(foc_init(&hall_foc, &hall_config));
	test_hall_valid = true;
	test_hall_state = 1U;
	set_current(&hall_foc, 5.0f);
	motor_process(&hall_foc, 0.001f);
	motor_process(&hall_foc, 0.001f);
	test_hall_state = 3U;
	motor_process(&hall_foc, 0.001f);
	assert(hall_foc.manager.sensor_valid_samples == 1U);
	motor_process(&hall_foc, 0.001f);
	motor_process(&hall_foc, 0.001f);
	assert(get_motor_state(&hall_foc) == MOTOR_ENABLED);

	foc_t invalid_encoder_foc;
	assert(foc_init(&invalid_encoder_foc, &encoder_config));
	test_position = NAN;
	set_current(&invalid_encoder_foc, 4.0f);
	motor_process(&invalid_encoder_foc, 0.001f);
	for (uint32_t i = 0U; i < 110U; i++) {
		motor_process(&invalid_encoder_foc, 0.001f);
	}
	assert(get_fault(&invalid_encoder_foc) == FAULT_ENCODER_INVALID);
	assert(get_motor_state(&invalid_encoder_foc) == MOTOR_FAULT_LATCHED);

	foc_config_t sensorless_config = config;
	sensorless_config.angle_source = ANGLE_SOURCE_SENSORLESS;
	sensorless_config.sensorless_align_time = 0.003f;
	sensorless_config.sensorless_ramp_time = 0.004f;
	sensorless_config.observer_validate_time = 0.003f;
	sensorless_config.observer_blend_time = 0.004f;
	sensorless_config.sensorless_start_timeout = 0.05f;
	foc_t sensorless_foc;
	assert(foc_init(&sensorless_foc, &sensorless_config));
	set_current(&sensorless_foc, 7.0f);
	motor_process(&sensorless_foc, 0.001f);
	assert(sensorless_foc.manager.start_state == START_ALIGN);
	assert(near(sensorless_foc.state.iq_set, 0.0f));
	for (uint32_t i = 0U; i < 3U; i++) {
		motor_process(&sensorless_foc, 0.001f);
	}
	assert(sensorless_foc.manager.start_state == START_OPENLOOP_RAMP);
	for (uint32_t i = 0U; i < 4U; i++) {
		motor_process(&sensorless_foc, 0.001f);
	}
	assert(sensorless_foc.manager.start_state == START_OBSERVER_VALIDATE);
	for (uint32_t i = 0U; i < 3U; i++) {
		sensorless_foc.state.observer_phase =
				sensorless_foc.manager.start_phase;
		sensorless_foc.state.observer_flux_alpha =
				sensorless_config.motor_flux_linkage;
		sensorless_foc.state.observer_flux_beta = 0.0f;
		motor_process(&sensorless_foc, 0.001f);
	}
	assert(sensorless_foc.manager.start_state == START_OBSERVER_BLEND);
	for (uint32_t i = 0U; i < 4U; i++) {
		motor_process(&sensorless_foc, 0.001f);
	}
	assert(get_motor_state(&sensorless_foc) == MOTOR_ENABLED);
	assert(near(sensorless_foc.state.iq_set, 7.0f));

	foc_t failed_sensorless_foc;
	assert(foc_init(&failed_sensorless_foc, &sensorless_config));
	set_current(&failed_sensorless_foc, 4.0f);
	motor_process(&failed_sensorless_foc, 0.001f);
	for (uint32_t i = 0U; i < 60U; i++) {
		failed_sensorless_foc.state.observer_flux_alpha = 0.0f;
		failed_sensorless_foc.state.observer_flux_beta = 0.0f;
		motor_process(&failed_sensorless_foc, 0.001f);
	}
	assert(get_fault(&failed_sensorless_foc) == FAULT_SENSORLESS_START);

	foc_config_t hfi_config = config;
	hfi_config.angle_source = ANGLE_SOURCE_HFI;
	hfi_config.motor_ld = 10.0e-6f;
	hfi_config.motor_lq = 20.0e-6f;
	hfi_config.hfi_settle_time = 0.002f;
	hfi_config.hfi_settle_timeout = 0.01f;
	hfi_config.hfi_validate_time = 0.002f;
	hfi_config.hfi_start_timeout = 0.05f;
	hfi_config.hfi_response_min = 0.1f;
	hfi_config.hfi_enter_speed = 100.0f;
	hfi_config.hfi_exit_speed = 200.0f;
	hfi_config.hfi_enter_time = 0.002f;
	hfi_config.hfi_exit_time = 0.002f;
	hfi_config.hfi_blend_time = 0.003f;
	foc_t hfi_foc;
	test_bus_voltage = 48.0f;
	assert(foc_init(&hfi_foc, &hfi_config));
	set_current(&hfi_foc, 8.0f);
	motor_process(&hfi_foc, 0.001f);
	assert(hfi_foc.manager.hfi_start_state == HFI_START_PRECHECK);
	motor_process(&hfi_foc, 0.001f);
	assert(hfi_foc.manager.hfi_start_state == HFI_START_SETTLE);
	motor_process(&hfi_foc, 0.001f);
	motor_process(&hfi_foc, 0.001f);
	assert(hfi_foc.manager.hfi_start_state == HFI_START_SCAN);
	for (uint32_t i = 0U; i < hfi_config.hfi_samples; i++) {
		float angle = 2.0f * 3.14159265359f * (float)i /
				(float)hfi_config.hfi_samples;
		hfi_foc.state.hfi_response[i] = cosf(2.0f * angle);
	}
	hfi_foc.state.hfi_ready = true;
	motor_process(&hfi_foc, 0.001f);
	assert(hfi_foc.manager.hfi_start_state == HFI_START_RESOLVE_POLARITY);
	motor_process(&hfi_foc, 0.001f);
	assert(hfi_foc.manager.hfi_start_state == HFI_START_VALIDATE);
	motor_process(&hfi_foc, 0.001f);
	motor_process(&hfi_foc, 0.001f);
	assert(hfi_foc.manager.hfi_start_state == HFI_START_TRACK);
	assert(get_motor_state(&hfi_foc) == MOTOR_ENABLED);
	assert(near(hfi_foc.state.iq_set, 8.0f));
	hfi_foc.state.observer_pll_speed = 250.0f;
	hfi_foc.state.observer_flux_alpha = hfi_config.motor_flux_linkage;
	hfi_foc.state.observer_flux_beta = 0.0f;
	motor_process(&hfi_foc, 0.001f);
	motor_process(&hfi_foc, 0.001f);
	assert(hfi_foc.manager.hfi_start_state == HFI_START_BLEND_TO_OBSERVER);
	for (uint32_t i = 0U; i < 3U; i++) {
		motor_process(&hfi_foc, 0.001f);
	}
	assert(hfi_foc.manager.hfi_start_state == HFI_START_OBSERVER);
	assert(near(hfi_foc.manager.hfi_observer_blend, 1.0f));
	hfi_foc.state.observer_pll_speed = 50.0f;
	motor_process(&hfi_foc, 0.001f);
	motor_process(&hfi_foc, 0.001f);
	assert(hfi_foc.manager.hfi_start_state == HFI_START_BLEND_TO_HFI);
	for (uint32_t i = 0U; i < 3U; i++) {
		motor_process(&hfi_foc, 0.001f);
	}
	assert(hfi_foc.manager.hfi_start_state == HFI_START_TRACK);
	assert(near(hfi_foc.manager.hfi_observer_blend, 0.0f));

	foc_t failed_hfi_foc;
	assert(foc_init(&failed_hfi_foc, &hfi_config));
	test_bus_voltage = 0.0f;
	set_current(&failed_hfi_foc, 4.0f);
	motor_process(&failed_hfi_foc, 0.001f);
	motor_process(&failed_hfi_foc, 0.001f);
	assert(get_fault(&failed_hfi_foc) == FAULT_HFI_PRECHECK);
	test_bus_voltage = 48.0f;

	foc_config_t detection_config = config;
	detection_config.detection_settle_time = 0.002f;
	detection_config.detection_measure_time = 0.003f;
	foc_t detection_foc;
	assert(foc_init(&detection_foc, &detection_config));
	test_persist_result = true;
	assert(request_parameter_detection(&detection_foc,
			DETECT_PARAMETER_RESISTANCE));
	motor_process(&detection_foc, 0.001f);
	assert(get_motor_state(&detection_foc) == MOTOR_DETECTING);
	assert(detection_foc.manager.detection_state == DETECT_PRECHECK);
	motor_process(&detection_foc, 0.001f);
	assert(detection_foc.manager.detection_state ==
			DETECT_RESISTANCE_SETTLE);
	motor_process(&detection_foc, 0.001f);
	motor_process(&detection_foc, 0.001f);
	assert(detection_foc.manager.detection_state ==
			DETECT_RESISTANCE_MEASURE);
	for (uint32_t i = 0U; i < 3U; i++) {
		detection_foc.state.id = 5.0f;
		detection_foc.state.vd = 0.075f;
		motor_process(&detection_foc, 0.001f);
	}
	assert(detection_foc.manager.detection_state == DETECT_VALIDATE);
	motor_process(&detection_foc, 0.001f);
	motor_process(&detection_foc, 0.001f);
	assert(get_motor_state(&detection_foc) == MOTOR_DISABLED);
	const detection_result_t *detection_result =
			get_parameter_detection_result(&detection_foc);
	assert(detection_result->success);
	assert(detection_result->valid_fields == DETECT_PARAMETER_RESISTANCE);
	assert(near(detection_result->motor_resistance, 0.015f));
	assert(near(test_persisted_detection.motor_resistance, 0.015f));
	assert(near(detection_foc.config.motor_resistance,
			detection_config.motor_resistance));

	foc_t cancelled_detection_foc;
	assert(foc_init(&cancelled_detection_foc, &detection_config));
	assert(request_parameter_detection(&cancelled_detection_foc,
			DETECT_PARAMETER_RESISTANCE));
	motor_process(&cancelled_detection_foc, 0.001f);
	cancel_parameter_detection(&cancelled_detection_foc);
	motor_process(&cancelled_detection_foc, 0.001f);
	assert(get_motor_state(&cancelled_detection_foc) == MOTOR_DISABLED);
	assert(cancelled_detection_foc.manager.detection_state == DETECT_CANCELLED);
	assert(!test_pwm_enabled);

	foc_config_t inductance_config = detection_config;
	inductance_config.detection_inductance_step_time = 0.001f;
	inductance_config.detection_inductance_cycles = 2U;
	inductance_config.detection_min_didt = 100.0f;
	foc_t inductance_foc;
	assert(foc_init(&inductance_foc, &inductance_config));
	assert(request_parameter_detection(&inductance_foc,
			DETECT_PARAMETER_INDUCTANCE));
	motor_process(&inductance_foc, 0.001f);
	motor_process(&inductance_foc, 0.001f);
	assert(inductance_foc.manager.detection_state == DETECT_INDUCTANCE);
	for (uint32_t i = 0U; i < 8U; i++) {
		bool q_axis = inductance_foc.manager.detection_axis != 0U;
		float current = q_axis ? inductance_foc.state.iq_set :
				inductance_foc.state.id_set;
		float previous = inductance_foc.manager.detection_previous_current;
		float inductance = q_axis ? 20.0e-6f : 10.0e-6f;
		float voltage = inductance_config.motor_resistance * current +
				inductance * (current - previous) /
				inductance_config.detection_inductance_step_time;
		if (q_axis) {
			inductance_foc.state.iq = current;
			inductance_foc.state.vq = voltage;
		} else {
			inductance_foc.state.id = current;
			inductance_foc.state.vd = voltage;
		}
		motor_process(&inductance_foc, 0.001f);
	}
	assert(inductance_foc.manager.detection_state == DETECT_SALIENCY);
	motor_process(&inductance_foc, 0.001f);
	motor_process(&inductance_foc, 0.001f);
	motor_process(&inductance_foc, 0.001f);
	const detection_result_t *inductance_result =
			get_parameter_detection_result(&inductance_foc);
	assert(inductance_result->success);
	assert(near(inductance_result->motor_ld, 10.0e-6f));
	assert(near(inductance_result->motor_lq, 20.0e-6f));

	foc_config_t flux_config = detection_config;
	flux_config.detection_flux_ramp_time = 0.003f;
	flux_config.detection_flux_settle_time = 0.002f;
	flux_config.detection_flux_measure_time = 0.003f;
	foc_t flux_foc;
	assert(foc_init(&flux_foc, &flux_config));
	assert(request_parameter_detection(&flux_foc,
			DETECT_PARAMETER_FLUX_LINKAGE));
	motor_process(&flux_foc, 0.001f);
	motor_process(&flux_foc, 0.001f);
	assert(flux_foc.manager.detection_state == DETECT_FLUX_LINKAGE);
	for (uint32_t i = 0U; i < 3U; i++) {
		motor_process(&flux_foc, 0.001f);
	}
	assert(flux_foc.manager.detection_axis == 1U);
	motor_process(&flux_foc, 0.001f);
	motor_process(&flux_foc, 0.001f);
	assert(flux_foc.manager.detection_axis == 2U);
	for (uint32_t i = 0U; i < 3U; i++) {
		flux_foc.state.electrical_speed = flux_config.detection_flux_speed;
		flux_foc.state.id = 0.0f;
		flux_foc.state.iq = flux_config.detection_flux_current;
		flux_foc.state.vq = flux_config.motor_resistance *
				flux_foc.state.iq + flux_foc.state.electrical_speed *
				flux_config.motor_flux_linkage;
		motor_process(&flux_foc, 0.001f);
	}
	assert(flux_foc.manager.detection_state == DETECT_VALIDATE);
	motor_process(&flux_foc, 0.001f);
	motor_process(&flux_foc, 0.001f);
	const detection_result_t *flux_result =
			get_parameter_detection_result(&flux_foc);
	assert(flux_result->success);
	assert(near(flux_result->motor_flux_linkage,
			flux_config.motor_flux_linkage));

	foc_config_t hall_detection_config = detection_config;
	hall_detection_config.detection_hall_speed = 1000.0f;
	hall_detection_config.detection_hall_rotations = 1U;
	hall_detection_config.detection_hall_min_samples = 2U;
	hall_detection_config.detection_hall_timeout = 0.05f;
	foc_t hall_detection_foc;
	assert(foc_init(&hall_detection_foc, &hall_detection_config));
	test_hall_valid = true;
	assert(request_parameter_detection(&hall_detection_foc,
			DETECT_PARAMETER_HALL_TABLE));
	motor_process(&hall_detection_foc, 0.001f);
	motor_process(&hall_detection_foc, 0.001f);
	assert(hall_detection_foc.manager.detection_state == DETECT_HALL_TABLE);
	const uint8_t hall_for_sector[6] = {1U, 5U, 4U, 6U, 2U, 3U};
	for (uint32_t sample = 0U; sample < 12U; sample++) {
		uint32_t sector = sample / 2U;
		test_hall_state = hall_for_sector[sector];
		hall_detection_foc.state.openloop_phase =
				(float)sector * 3.14159265359f / 3.0f;
		motor_process(&hall_detection_foc, 0.001f);
	}
	assert(hall_detection_foc.manager.detection_state == DETECT_VALIDATE);
	motor_process(&hall_detection_foc, 0.001f);
	motor_process(&hall_detection_foc, 0.001f);
	const detection_result_t *hall_detection_result =
			get_parameter_detection_result(&hall_detection_foc);
	assert(hall_detection_result->success);
	for (uint32_t sector = 0U; sector < 6U; sector++) {
		assert(hall_detection_result->hall_table[hall_for_sector[sector]] ==
				(int8_t)sector);
	}
	assert(hall_detection_result->hall_table[0] == -1);
	assert(hall_detection_result->hall_table[7] == -1);
	test_hall_valid = false;

	foc_config_t encoder_detection_config = detection_config;
	encoder_detection_config.detection_encoder_speed = 1000.0f;
	encoder_detection_config.detection_encoder_settle_time = 0.002f;
	encoder_detection_config.detection_encoder_electrical_rotations = 1U;
	encoder_detection_config.detection_encoder_timeout = 0.05f;
	foc_t encoder_detection_foc;
	assert(foc_init(&encoder_detection_foc, &encoder_detection_config));
	const float detected_offset = 0.3f;
	const float detected_pole_pairs = 7.0f;
	test_position = -detected_offset / detected_pole_pairs;
	assert(request_parameter_detection(&encoder_detection_foc,
			DETECT_PARAMETER_ENCODER));
	motor_process(&encoder_detection_foc, 0.001f);
	motor_process(&encoder_detection_foc, 0.001f);
	assert(encoder_detection_foc.manager.detection_state == DETECT_ENCODER);
	motor_process(&encoder_detection_foc, 0.001f);
	motor_process(&encoder_detection_foc, 0.001f);
	assert(encoder_detection_foc.manager.detection_axis == 1U);
	for (uint32_t sample = 0U; sample < 7U; sample++) {
		test_position += 2.0f * 3.14159265359f /
				(detected_pole_pairs * 7.0f);
		encoder_detection_foc.state.openloop_phase = fmodf(
				2.0f * 3.14159265359f * (float)(sample + 1U) / 7.0f,
				2.0f * 3.14159265359f);
		motor_process(&encoder_detection_foc, 0.001f);
	}
	assert(encoder_detection_foc.manager.detection_state == DETECT_VALIDATE);
	motor_process(&encoder_detection_foc, 0.001f);
	motor_process(&encoder_detection_foc, 0.001f);
	const detection_result_t *encoder_detection_result =
			get_parameter_detection_result(&encoder_detection_foc);
	assert(encoder_detection_result->success);
	assert(encoder_detection_result->motor_pole_pairs == 7U);
	assert(!encoder_detection_result->encoder_inverted);
	assert(near(encoder_detection_result->encoder_electrical_offset,
			detected_offset));

	foc_t inverted_encoder_foc;
	assert(foc_init(&inverted_encoder_foc, &encoder_detection_config));
	const float inverted_offset = 0.4f;
	test_position = inverted_offset / detected_pole_pairs;
	assert(request_parameter_detection(&inverted_encoder_foc,
			DETECT_PARAMETER_ENCODER));
	motor_process(&inverted_encoder_foc, 0.001f);
	motor_process(&inverted_encoder_foc, 0.001f);
	motor_process(&inverted_encoder_foc, 0.001f);
	motor_process(&inverted_encoder_foc, 0.001f);
	for (uint32_t sample = 0U; sample < 7U; sample++) {
		test_position -= 2.0f * 3.14159265359f /
				(detected_pole_pairs * 7.0f);
		inverted_encoder_foc.state.openloop_phase = fmodf(
				2.0f * 3.14159265359f * (float)(sample + 1U) / 7.0f,
				2.0f * 3.14159265359f);
		motor_process(&inverted_encoder_foc, 0.001f);
	}
	motor_process(&inverted_encoder_foc, 0.001f);
	motor_process(&inverted_encoder_foc, 0.001f);
	const detection_result_t *inverted_encoder_result =
			get_parameter_detection_result(&inverted_encoder_foc);
	assert(inverted_encoder_result->success);
	assert(inverted_encoder_result->encoder_inverted);
	assert(inverted_encoder_result->motor_pole_pairs == 7U);
	assert(near(inverted_encoder_result->encoder_electrical_offset,
			inverted_offset));

	foc_t failed_foc;
	test_calibration_allowed = false;
	assert(!foc_init(&failed_foc, &config));
	assert(!failed_foc.initialized);
	set_current(&failed_foc, 10.0f);
	assert(failed_foc.run_state == RUN_STATE_OFF);
	assert(!test_pwm_enabled);
	puts("soulde_foc tests passed");
	return 0;
}
