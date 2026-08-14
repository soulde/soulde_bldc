#ifndef SOULDE_FOC_INTERNAL_H
#define SOULDE_FOC_INTERNAL_H

static inline float clampf(float value, float minimum, float maximum) {
	if (value < minimum) {
		return minimum;
	}
	if (value > maximum) {
		return maximum;
	}
	return value;
}

static inline float clamp_absf(float value, float maximum) {
	return clampf(value, -maximum, maximum);
}

static inline float squaref(float value) {
	return value * value;
}

#endif
