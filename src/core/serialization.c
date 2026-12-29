#include "serialization.h"

#include <string.h>
#include <float.h>

_Static_assert(sizeof(float) == 4, "32-bit float required");

_Static_assert(FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 &&
               FLT_MAX_EXP == 128 &&
               FLT_MIN_EXP == -125,
               "Binary32 float required");

void nv_encode_f32_le(uint8_t *data, float value) {
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));

    for (unsigned int i = 0; i < 4; i++) {
        data[i] = (uint8_t)(bits >> (8 * i));
    }
}

float nv_decode_f32_le(const uint8_t *data) {
    uint32_t bits = 0;
    float value;

    for (unsigned int i = 0; i < 4; i++) {
        bits |= (uint32_t)data[i] << (8 * i);
    }

    memcpy(&value, &bits, sizeof(value));

    return value;
}

void nv_encode_u64_le(uint8_t *data, uint64_t value) {
    for (unsigned int i = 0; i < 8; i++) {
        data[i] = (uint8_t)(value >> (8 * i));
    }
}

uint64_t nv_decode_u64_le(const uint8_t *data) {
    uint64_t value = 0;

    for (unsigned int i = 0; i < 8; i++) {
        value |= (uint64_t)data[i] << (8 * i);
    }

    return value;
}
