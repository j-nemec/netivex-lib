#include <stdio.h>
#include <assert.h>
#include <string.h>

#include "serialization.h"

static void test_float_encode(void) {
    uint8_t data[4];

    const uint8_t expected[] = {
        0x00, 0x00, 0x80, 0x3F
    };

    nv_encode_f32_le(data, 1.0f);

    assert(memcmp(data, expected, 4) == 0);

    puts("[OK] Float32 encoding");
}

static void test_float_decode(void) {
    const uint8_t data[] = {
        0x00, 0x00, 0x20, 0xC1
    };

    float value = nv_decode_f32_le(data);

    assert(value == -10.0f);

    puts("[OK] Float32 decoding");
}

static void test_uint64_encode(void) {
    uint8_t data[8];

    const uint8_t expected[] = {
        0xEF, 0xCD, 0xAB, 0x89,
        0x67, 0x45, 0x23, 0x01
    };

    nv_encode_u64_le(data, UINT64_C(0x0123456789ABCDEF));

    assert(memcmp(data, expected, 8) == 0);

    puts("[OK] Uint64 encoding");
}

static void test_uint64_decode(void) {
    const uint8_t data[] = {
        0xEF, 0xCD, 0xAB, 0x89,
        0x67, 0x45, 0x23, 0x01
    };

    uint64_t value = nv_decode_u64_le(data);

    assert(value == UINT64_C(0x0123456789ABCDEF));

    puts("[OK] Uint64 decoding");
}

static void test_uint64_limits(void) {
    uint8_t data[8];

    nv_encode_u64_le(data, 0);
    assert(nv_decode_u64_le(data) == 0);

    nv_encode_u64_le(data, UINT64_MAX);
    assert(nv_decode_u64_le(data) == UINT64_MAX);

    puts("[OK] Uint64 boundary values");
}

int main(void) {
    test_float_encode();
    test_float_decode();
    test_uint64_encode();
    test_uint64_decode();
    test_uint64_limits();

    puts("\nNetivex: All serialization tests passed.");

    return 0;
}

