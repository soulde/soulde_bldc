#ifndef SOULDE_FOC_MODULATION_H
#define SOULDE_FOC_MODULATION_H

#include <stdint.h>

void space_vector_modulation(float alpha, float beta, float max_mod,
		uint32_t period, uint32_t duty[3], uint8_t *sector);

#endif
