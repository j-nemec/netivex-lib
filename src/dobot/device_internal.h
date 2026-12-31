#ifndef NETIVEX_DEVICE_INTERNAL_H
#define NETIVEX_DEVICE_INTERNAL_H

#include <stdint.h>
#include <stddef.h>

#include "netivex.h"
#include "serial.h"

struct nv_dobot {
    nv_serial_t serial;

    int timeout_ms;
    int communication_ok;
    int motion_ready;
};

typedef enum {
    NV_PTP_MODE_JUMP = 0x00,
    NV_PTP_MODE_MOVJ = 0x01,
    NV_PTP_MODE_MOVL = 0x02,
    NV_PTP_MODE_MOVL_RELATIVE = 0x07
} nv_ptp_mode_t;

static inline void nv_dobot_invalidate_communication(nv_dobot_t *robot) {
    robot->communication_ok = 0;
    robot->motion_ready = 0;
}

int nv_dobot_home_enqueue_until(nv_dobot_t *robot, uint64_t *index, int64_t deadline);
int nv_dobot_ptp_enqueue_until(nv_dobot_t *robot, nv_ptp_mode_t mode, const nv_ptp_target_t *target, uint64_t *index,
                               int64_t deadline);

int nv_dobot_exchange(nv_dobot_t *robot, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length,
                      uint8_t *response, size_t response_length);
int nv_dobot_exchange_until(nv_dobot_t *robot, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length,
                            uint8_t *response, size_t response_length, int64_t deadline);
int nv_dobot_get_alarms_until(nv_dobot_t *robot, nv_alarms_t *alarms, int64_t deadline);
int nv_dobot_queue_wait_until(nv_dobot_t *robot, uint64_t target_index, int64_t deadline);
int nv_dobot_queue_get_index_until(nv_dobot_t *robot, uint64_t *index, int64_t deadline);
int nv_dobot_queue_start_until(nv_dobot_t *robot, int64_t deadline);
int nv_dobot_queue_stop_until(nv_dobot_t *robot, int64_t deadline);
int nv_dobot_queue_clear_until(nv_dobot_t *robot, int64_t deadline);

#endif
