#include "device_internal.h"
#include "serialization.h"

#include <errno.h>
#include <stddef.h>

int nv_dobot_queue_get_index(nv_dobot_t *robot, uint64_t *index) {
    if (robot == NULL || index == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint8_t response[8];

    if (nv_dobot_exchange(robot, 0xF6, 0x00, NULL, 0, response, sizeof(response)) < 0) {
        return -1;
    }

    *index = nv_decode_u64_le(response);

    return 0;
}

static int queue_command(nv_dobot_t *robot, uint8_t id) {
    if (robot == NULL) {
        errno = EINVAL;
        return -1;
    }

    return nv_dobot_exchange(robot, id, 0x01, NULL, 0, NULL, 0);
}

int nv_dobot_queue_start(nv_dobot_t *robot) {
    return queue_command(robot, 0xF0);
}

int nv_dobot_queue_stop(nv_dobot_t *robot) {
    return queue_command(robot, 0xF1);
}

int nv_dobot_queue_clear(nv_dobot_t *robot) {
    return queue_command(robot, 0xF5);
}
