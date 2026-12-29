#include "device_internal.h"

#include <errno.h>
#include <stddef.h>

int nv_dobot_get_alarms_until(nv_dobot_t *robot, nv_alarms_t *alarms, int64_t deadline) {
    if (robot == NULL || alarms == NULL) {
        errno = EINVAL;
        return -1;
    }

    nv_alarms_t response;

    if (nv_dobot_exchange_until(robot, 0x14, 0x00, NULL, 0, response.bits, sizeof(response.bits), deadline) < 0) {
        return -1;
    }

    *alarms = response;

    return 0;
}

int nv_dobot_get_alarms(nv_dobot_t *robot, nv_alarms_t *alarms) {
    if (robot == NULL || alarms == NULL) {
        errno = EINVAL;
        return -1;
    }

    int64_t deadline;

    if (nv_serial_make_deadline(robot->timeout_ms, &deadline) < 0) {
        return -1;
    }

    return nv_dobot_get_alarms_until(robot, alarms, deadline);
}

int nv_alarms_is_active(const nv_alarms_t *alarms, unsigned int alarm_id) {
    if (alarms == NULL || alarm_id >= NV_ALARM_COUNT) {
        errno = EINVAL;
        return -1;
    }

    return (alarms->bits[alarm_id / 8] & (1u << (alarm_id % 8))) != 0;
}

int nv_dobot_clear_alarms(nv_dobot_t *robot) {
    if (robot == NULL) {
        errno = EINVAL;
        return -1;
    }

    return nv_dobot_exchange(robot, 0x14, 0x01, NULL, 0, NULL, 0);
}

