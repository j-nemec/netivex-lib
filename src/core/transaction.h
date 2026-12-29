#ifndef NETIVEX_TRANSACTION_H
#define NETIVEX_TRANSACTION_H

#include <stdint.h>
#include <stddef.h>

#include "serial.h"

int nv_transaction(
    const nv_serial_t *serial,
    uint8_t id,
    uint8_t ctrl,
    const uint8_t *params,
    size_t params_length,
    uint8_t *response,
    size_t response_capacity,
    size_t expected_response_length,
    int timeout_ms
);

int nv_transaction_until(const nv_serial_t *serial, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length, uint8_t *response, size_t response_capacity, size_t expected_response_length, int64_t deadline);

#endif

