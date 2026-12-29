#include "device_internal.h"
#include "serialization.h"

#include <errno.h>
#include <stddef.h>

int nv_dobot_home_enqueue(nv_dobot_t *robot, uint64_t *index) {
    if (robot == NULL || index == NULL) {
        errno = EINVAL;
        return -1;
    }

    const uint8_t params[4] = {0};

    uint8_t response[8];

    if (nv_dobot_exchange(robot, 0x1F, 0x03, params, sizeof(params), response, sizeof(response)) < 0) {
        return -1;
    }

    *index = nv_decode_u64_le(response);

    return 0;
}
