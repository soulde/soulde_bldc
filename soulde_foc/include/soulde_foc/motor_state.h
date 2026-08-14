#ifndef SOULDE_FOC_MOTOR_STATE_H
#define SOULDE_FOC_MOTOR_STATE_H

#include <stdbool.h>
#include <stdint.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Advance motor startup, running, stopping, boot, and fault states. */
void motor_process(foc_t *foc, float dt);

/** Request motor operation from the disabled state. */
bool enable_motor(foc_t *foc);

/** Request a controlled current ramp-down and PWM shutdown. */
void disable_motor(foc_t *foc);

/** Request bootloader entry after storing a platform-defined magic value. */
bool request_bootloader(foc_t *foc, uint32_t magic);

/** Return the current top-level motor state. */
motor_state_t get_motor_state(const foc_t *foc);

#ifdef __cplusplus
}
#endif

#endif
