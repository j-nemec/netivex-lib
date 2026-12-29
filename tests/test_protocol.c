#include <stdio.h>
#include <assert.h>
#include <string.h>

#include "protocol.h"

static void test_checksum(void) {
    const uint8_t get_pose[] = {0x0A, 0x00};
    const uint8_t queue_start[] = {0xF0, 0x01};
    const uint8_t queue_stop[] = {0xF1, 0x01};

    assert(nv_checksum(get_pose, 2) == 0xF6);
    assert(nv_checksum(queue_start, 2) == 0x0F);
    assert(nv_checksum(queue_stop, 2) == 0x0E);

    puts("[OK] Checksum");
}

static void test_frame_get_pose(void) {
    uint8_t frame[NV_FRAME_MAX_SIZE];

    const uint8_t expected[] = {
        0xAA, 0xAA, 0x02,
        0x0A, 0x00, 0xF6
    };

    size_t length = nv_frame_encode(0x0A, 0x00, NULL, 0, frame, sizeof(frame));

    assert(length == sizeof(expected));
    assert(memcmp(frame, expected, length) == 0);

    puts("[OK] GetPose frame");
}

static void test_frame_home(void) {
    uint8_t frame[NV_FRAME_MAX_SIZE];

    const uint8_t params[] = {
        0x00, 0x00, 0x00, 0x00
    };

    const uint8_t expected[] = {
        0xAA, 0xAA, 0x06,
        0x1F, 0x03,
        0x00, 0x00, 0x00, 0x00,
        0xDE
    };

    size_t length = nv_frame_encode(0x1F, 0x03, params, sizeof(params), frame, sizeof(frame));

    assert(length == sizeof(expected));
    assert(memcmp(frame, expected, length) == 0);

    puts("[OK] HOME frame");
}

static void test_invalid_arguments(void) {
    uint8_t frame[NV_FRAME_MAX_SIZE];

    assert(nv_frame_encode(0x0A, 0x00, NULL, 0, frame, 5) == 0);
    assert(nv_frame_encode(0x0A, 0x00, NULL, 1, frame, sizeof(frame)) == 0);
    assert(nv_frame_encode(0x0A, 0x00, NULL, 0, NULL, 259) == 0);

    puts("[OK] Invalid arguments");
}

static void test_frame_decode(void) {
    const uint8_t frame[] = {
        0xAA, 0xAA, 0x0A,
        0xF6, 0x00,
        0x01, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x09
    };

    nv_frame_view_t decoded;

    size_t length = nv_frame_decode(frame, sizeof(frame), &decoded);

    assert(length == sizeof(frame));
    assert(decoded.id == 0xF6);
    assert(decoded.ctrl == 0x00);
    assert(decoded.params_length == 8);
    assert(decoded.params[0] == 0x01);

    puts("[OK] Frame decoding");
}

static void test_invalid_frame(void){
    uint8_t frame[] = {
        0xAA, 0xAA, 0x02,
        0x0A, 0x00, 0xF6
    };

    nv_frame_view_t decoded;

    // Neúplný rámec
    assert(nv_frame_decode(frame, 5, &decoded) == 0);

    // Poškozená hlavička
    frame[0] = 0xAB;
    assert(nv_frame_decode(frame, sizeof(frame), &decoded) == 0);
    frame[0] = 0xAA;

    // Nesprávná délka
    frame[2] = 0x03;
    assert(nv_frame_decode(frame, sizeof(frame), &decoded) == 0);
    frame[2] = 0x02;

    // Nesprávný checksum
    frame[5] = 0xF7;
    assert(nv_frame_decode(frame, sizeof(frame), &decoded) == 0);

    puts("[OK] Invalid frames rejected");
}

static void test_frame_boundaries(void) {
    uint8_t frame[NV_FRAME_MAX_SIZE];
    uint8_t params[NV_MAX_PARAMS_SIZE + 1];

    nv_frame_view_t decoded;

    for (size_t i = 0; i < sizeof(params); i++) {
        params[i] = (uint8_t)i;
    }

    // Největší povolený rámec
    size_t length = nv_frame_encode(0x54, 0x03, params, NV_MAX_PARAMS_SIZE, frame, sizeof(frame));

    assert(length == NV_FRAME_MAX_SIZE);
    assert(frame[2] == 255);

    // Dekódování maximálního rámce
    assert(nv_frame_decode(frame, length, &decoded) == length);
    assert(decoded.params_length == NV_MAX_PARAMS_SIZE);
    assert(memcmp(decoded.params, params, NV_MAX_PARAMS_SIZE) == 0);

    // Překročení maximální délky
    assert(nv_frame_encode(0x54, 0x03, params, NV_MAX_PARAMS_SIZE + 1, frame, sizeof(frame)) == 0);

    puts("[OK] Frame boundary values");
}

int main(void) {
    test_checksum();
    test_frame_get_pose();
    test_frame_home();
    test_invalid_arguments();

    test_frame_decode();
    test_invalid_frame();
    test_frame_boundaries();

    puts("\nNetivex: All protocol tests passed.");

    return 0;
}

