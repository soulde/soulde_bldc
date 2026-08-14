#ifndef SOULDE_FOC_TRANSFORMS_H
#define SOULDE_FOC_TRANSFORMS_H

#include <stdbool.h>

void clarke_transform(float current_a, float current_b,
		float *alpha, float *beta);
void park_transform(float alpha, float beta, float sine, float cosine,
		float *direct, float *quadrature);
void inverse_park_transform(float direct, float quadrature,
		float sine, float cosine, float *alpha, float *beta);

#endif
