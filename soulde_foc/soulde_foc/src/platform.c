#include "soulde_foc/platform.h"

#include <stddef.h>

#if defined(__GNUC__) || defined(__clang__)
#define SOULDE_FOC_WEAK __attribute__((weak))
#else
#define SOULDE_FOC_WEAK
#endif

SOULDE_FOC_WEAK bool read_current_samples_raw(float raw[2]) {
	if (raw != NULL) {
		raw[0] = 0.0f;
		raw[1] = 0.0f;
	}
	return false;
}

SOULDE_FOC_WEAK void configure_current_sample_pair(current_pair_t pair) {
	(void)pair;
}

SOULDE_FOC_WEAK bool begin_current_offset_calibration(void) {
	return false;
}

SOULDE_FOC_WEAK void end_current_offset_calibration(bool success) {
	(void)success;
}

SOULDE_FOC_WEAK void delay_microseconds(uint32_t microseconds) {
	(void)microseconds;
}

SOULDE_FOC_WEAK float read_bus_voltage(void) {
	return 0.0f;
}

SOULDE_FOC_WEAK float read_electrical_phase(void) {
	return 0.0f;
}

SOULDE_FOC_WEAK float read_electrical_speed(void) {
	return 0.0f;
}

SOULDE_FOC_WEAK float read_position(void) {
	return 0.0f;
}

SOULDE_FOC_WEAK float read_secondary_position(void) {
	return 0.0f;
}

SOULDE_FOC_WEAK bool read_encoder_index_found(void) {
	return false;
}

SOULDE_FOC_WEAK bool read_hall_state(uint8_t *state) {
	(void)state;
	return false;
}

SOULDE_FOC_WEAK void write_pwm_duty(
		const uint32_t duty[3], uint32_t period) {
	(void)duty;
	(void)period;
}

SOULDE_FOC_WEAK void set_pwm_enabled(bool enable) {
	(void)enable;
}

SOULDE_FOC_WEAK void notify_fault(fault_code_t fault) {
	(void)fault;
}

SOULDE_FOC_WEAK bool write_boot_magic(uint32_t magic) {
	(void)magic;
	return false;
}

SOULDE_FOC_WEAK void system_reset(void) {
}

SOULDE_FOC_WEAK bool persist_detected_parameters(
		const detection_result_t *result) {
	(void)result;
	return false;
}
