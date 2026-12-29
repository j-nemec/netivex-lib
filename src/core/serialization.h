#ifndef NETIVEX_SERIALIZATION_H
#define NETIVEX_SERIALIZATION_H

#include <stdint.h>

void nv_encode_f32_le(uint8_t *data, float value);
float nv_decode_f32_le(const uint8_t *data);
void nv_encode_u64_le(uint8_t *data, uint64_t value);
uint64_t nv_decode_u64_le(const uint8_t *data);

#endif

