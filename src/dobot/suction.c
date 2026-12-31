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
        nv_dobot_invalidate_communication(robot);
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

int nv_dobot_suction_on(nv_dobot_t *robot) {
    const nv_suction_state_t state = {.enabled = 1, .sucking = 1};

    return nv_dobot_suction_set(robot, &state);
}

int nv_dobot_suction_off(nv_dobot_t *robot) {
    const nv_suction_state_t state = {.enabled = 1, .sucking = 0};

    return nv_dobot_suction_set(robot, &state);
}

int nv_dobot_suction_disable(nv_dobot_t *robot) {
    const nv_suction_state_t state = {.enabled = 0, .sucking = 0};

    return nv_dobot_suction_set(robot, &state);
}
