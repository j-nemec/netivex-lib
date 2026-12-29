#ifndef NETIVEX_DEVICE_INTERNAL_H
#define NETIVEX_DEVICE_INTERNAL_H

#include <stdint.h>
#include <stddef.h>

#include "netivex.h"
#include "serial.h"

struct nv_dobot
{
    nv_serial_t serial;

    int timeout_ms;
    int communication_ok;
};

int nv_dobot_exchange(nv_dobot_t *robot, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length, uint8_t *response, size_t response_length);
int nv_dobot_exchange_until(nv_dobot_t *robot, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length, uint8_t *response, size_t response_length, int64_t deadline);
int nv_dobot_get_alarms_until(nv_dobot_t *robot, nv_alarms_t *alarms, int64_t deadline);

#endif
