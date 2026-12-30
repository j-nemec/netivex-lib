#include "device_internal.h"
#include "serialization.h"

#include <errno.h>
#include <stddef.h>

int nv_dobot_home_enqueue_until(nv_dobot_t *robot, uint64_t *index, int64_t deadline) {
    if (robot == NULL || index == NULL) {
        errno = EINVAL;
        return -1;
    }

    const uint8_t params[4] = {0};
    uint8_t response[8];

    if (nv_dobot_exchange_until(robot, 0x1F, 0x03, params, sizeof(params), response, sizeof(response), deadline) < 0) {
        return -1;
    }

    *index = nv_decode_u64_le(response);

    return 0;
}

int nv_dobot_home_enqueue(nv_dobot_t *robot, uint64_t *index) {
    if (robot == NULL || index == NULL) {
        errno = EINVAL;
        return -1;
    }

    int64_t deadline;

    if (nv_serial_make_deadline(robot->timeout_ms, &deadline) < 0) {
        return -1;
    }

    return nv_dobot_home_enqueue_until(robot, index, deadline);
}
