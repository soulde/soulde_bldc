#ifndef SOULDE_FOC_DETECTION_H
#define SOULDE_FOC_DETECTION_H

#include <stdbool.h>
#include <stdint.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Request parameter detection from the disabled state. */
bool request_parameter_detection(foc_t *foc, uint32_t fields);

/** Request cancellation of the active parameter detection sequence. */
void cancel_parameter_detection(foc_t *foc);

/** Return the latest candidate result without modifying the active config. */
const detection_result_t *get_parameter_detection_result(const foc_t *foc);

/** Enter the detection sub-state machine after top-level authorization. */
void begin_parameter_detection(foc_t *foc);

/** Advance the active detection sub-state machine. */
void process_parameter_detection(foc_t *foc, float dt, bool cancel);

#ifdef __cplusplus
}
#endif

#endif
