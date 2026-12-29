#include "device_internal.h"
#include "transaction.h"

#include <stdlib.h>
#include <errno.h>

int nv_dobot_open(nv_dobot_t **robot, const char *device) {
    if (robot == NULL || device == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (*robot != NULL) {
        errno = EBUSY;
        return -1;
    }

    nv_dobot_t *instance = malloc(sizeof(*instance));

    if (instance == NULL) return -1;

    instance->serial = (nv_serial_t)NV_SERIAL_INIT;
    instance->timeout_ms = 2000;
    instance->communication_ok = 0;

    if (nv_serial_open(&instance->serial, device) < 0) {
        int saved_errno = errno;

        free(instance);

        errno = saved_errno;
        return -1;
    }

    instance->communication_ok = 1;

    *robot = instance;

    return 0;
}

int nv_dobot_close(nv_dobot_t **robot) {
    if (robot == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (*robot == NULL) return 0;
    int result = nv_serial_close(&(*robot)->serial);
    int saved_errno = errno;

    free(*robot);

    *robot = NULL;

    if (result < 0) errno = saved_errno;

    return result;
}

int nv_dobot_exchange(nv_dobot_t *robot, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length, uint8_t *response, size_t response_length) {
    if (robot == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (!robot->communication_ok) {
        errno = EIO;
        return -1;
    }

    int result = nv_transaction(&robot->serial, id, ctrl, params, params_length, response, response_length, response_length, robot->timeout_ms);

    if (result < 0) robot->communication_ok = 0;

    return result;
}
