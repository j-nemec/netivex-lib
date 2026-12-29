#ifndef NETIVEX_PROTOCOL_H
#define NETIVEX_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

#define NV_FRAME_HEADER       0xAAu
#define NV_FRAME_MIN_SIZE     6u
#define NV_FRAME_MAX_SIZE     259u
#define NV_MAX_PARAMS_SIZE    253u

typedef struct {
    uint8_t id;
    uint8_t ctrl;

    const uint8_t *params;
    size_t params_length;

} nv_frame_view_t;

uint8_t nv_checksum(const uint8_t *data, size_t length);
size_t nv_frame_encode(uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length, uint8_t *frame, size_t frame_capacity);
size_t nv_frame_decode(const uint8_t *frame, size_t frame_length, nv_frame_view_t *decoded);

#endif


