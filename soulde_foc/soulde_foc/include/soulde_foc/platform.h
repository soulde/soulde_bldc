#ifndef SOULDE_FOC_PLATFORM_H
#define SOULDE_FOC_PLATFORM_H

#include <stdbool.h>
#include <stdint.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Override these weak functions in the target project. The current samples are
 * raw[0] is ADC1 and raw[1] is ADC2. Sampling must be triggered in V0.
 */
bool read_current_samples_raw(float raw[2]);
void configure_current_sample_pair(current_pair_t pair);
bool begin_current_offset_calibration(void);
void end_current_offset_calibration(bool success);
void delay_microseconds(uint32_t microseconds);
float read_bus_voltage(void);
float read_electrical_phase(void);
float read_electrical_speed(void);
float read_position(void);
float read_secondary_position(void);
bool read_encoder_index_found(void);
bool read_hall_state(uint8_t *state);
void write_pwm_duty(const uint32_t duty[3], uint32_t period);
void set_pwm_enabled(bool enable);
void notify_fault(fault_code_t fault);
bool write_boot_magic(uint32_t magic);
void system_reset(void);
bool persist_detected_parameters(const detection_result_t *result);

#ifdef __cplusplus
}
#endif

#endif
