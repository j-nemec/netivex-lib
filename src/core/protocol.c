#include "protocol.h"

uint8_t nv_checksum(const uint8_t *data, size_t length) {
    uint8_t sum = 0;

    for (size_t i = 0; i < length; i++)
    {
        sum += data[i];
    }

    return (uint8_t)(0u - sum);
}

size_t nv_frame_encode(uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length, uint8_t *frame, size_t frame_capacity) {
    // Kontrola vstupních parametrů
    if (frame == NULL) return 0;
    if (params_length > NV_MAX_PARAMS_SIZE) return 0;
    if (params_length > 0 && params == NULL) return 0;

    size_t frame_length =
        NV_FRAME_MIN_SIZE + params_length;

    if (frame_capacity < frame_length) return 0;

    // Hlavička
    frame[0] = NV_FRAME_HEADER;
    frame[1] = NV_FRAME_HEADER;

    // Délka datové části
    frame[2] = (uint8_t)(params_length + 2);

    // Identifikátor a řídicí bajt
    frame[3] = id;
    frame[4] = ctrl;

    // Parametry příkazu
    for (size_t i = 0; i < params_length; i++) {
        frame[5 + i] = params[i];
    }

    // Kontrolní součet
    frame[frame_length - 1] = nv_checksum(frame + 3, params_length + 2);

    return frame_length;
}

size_t nv_frame_decode(const uint8_t *frame, size_t frame_length, nv_frame_view_t *decoded) {
    // Kontrola ukazatelů
    if (frame == NULL || decoded == NULL) return 0;
    // Kontrola velikosti rámce
    if (frame_length < NV_FRAME_MIN_SIZE || frame_length > NV_FRAME_MAX_SIZE) return 0;
    // Kontrola hlavičky
    if (frame[0] != NV_FRAME_HEADER || frame[1] != NV_FRAME_HEADER) return 0;
    // Kontrola datové části
    if (frame[2] < 2) return 0;
    size_t expected_length = (size_t)frame[2] + 4;
    if (frame_length != expected_length) return 0;
    // Kontrola checksumu
    if (nv_checksum(frame + 3, frame_length - 3) != 0) return 0;

    // Dekódování rámce
    decoded->id = frame[3];
    decoded->ctrl = frame[4];
    decoded->params = frame + 5;
    decoded->params_length = frame[2] - 2;

    return frame_length;
}

