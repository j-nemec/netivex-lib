#include "device_internal.h"

#include <errno.h>

int nv_dobot_suction_get(nv_dobot_t *robot, nv_suction_state_t *state) {
    if (robot == NULL || state == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint8_t response[2];

    if (nv_dobot_exchange(robot, 0x3E, 0x00, NULL, 0, response, sizeof(response)) < 0) {
        return -1;
    }

    if (response[0] > 1 || response[1] > 1) {
        robot->communication_ok = 0;
        errno = EPROTO;
        return -1;
    }

    *state = (nv_suction_state_t){.enabled = response[0], .sucking = response[1]};

    return 0;
}

int nv_dobot_suction_set(nv_dobot_t *robot, const nv_suction_state_t *state) {
    if (robot == NULL || state == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (state->enabled > 1 || state->sucking > 1 || (state->enabled == 0 && state->sucking == 1)) {
        errno = EINVAL;
        return -1;
    }

    const uint8_t params[2] = {state->enabled, state->sucking};

    return nv_dobot_exchange(robot, 0x3E, 0x01, params, sizeof(params), NULL, 0);
}
