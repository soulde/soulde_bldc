#ifndef SOULDE_FOC_APP_H
#define SOULDE_FOC_APP_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

void set_current(foc_t *foc, float current);
void set_brake_current(foc_t *foc, float current);
void set_speed(foc_t *foc, float electrical_speed);
void set_position(foc_t *foc, float position);
void set_mit_control(foc_t *foc, float position, float velocity,
		float feedforward_torque);
void set_handbrake_current(foc_t *foc, float current);
void set_openloop_current(foc_t *foc, float current, float electrical_speed);
void set_openloop_phase(foc_t *foc, float current, float electrical_phase);
void release_motor(foc_t *foc);
void stop_motor(foc_t *foc);
void set_runtime_current_limit(foc_t *foc, float max_current);

#ifdef __cplusplus
}
#endif

#endif
