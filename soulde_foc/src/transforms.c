#include "soulde_foc/transforms.h"

#define ONE_BY_SQRT3 0.57735026919f
#define TWO_BY_SQRT3 1.15470053838f

void clarke_transform(float current_a, float current_b,
		float *alpha, float *beta) {
	*alpha = current_a;
	*beta = current_a * ONE_BY_SQRT3 + current_b * TWO_BY_SQRT3;
}

void park_transform(float alpha, float beta, float sine, float cosine,
		float *direct, float *quadrature) {
	*direct = cosine * alpha + sine * beta;
	*quadrature = cosine * beta - sine * alpha;
}

void inverse_park_transform(float direct, float quadrature,
		float sine, float cosine, float *alpha, float *beta) {
	*alpha = cosine * direct - sine * quadrature;
	*beta = cosine * quadrature + sine * direct;
}
