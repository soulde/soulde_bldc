#ifndef SOULDE_FOC_PROTECTION_H
#define SOULDE_FOC_PROTECTION_H

#include <stdbool.h>
#include "types.h"

bool check_protection(foc_t *foc);
void trigger_fault(foc_t *foc, fault_code_t fault);
fault_code_t get_fault(const foc_t *foc);
bool clear_fault(foc_t *foc);

#endif
