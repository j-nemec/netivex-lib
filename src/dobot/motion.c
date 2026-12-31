#include "device_internal.h"

#include <math.h>
#include <errno.h>

int nv_dobot_motion_prepare(nv_dobot_t *robot, int timeout_ms) {
    if (robot == NULL || timeout_ms <= 0) {
        errno = EINVAL;
        return -1;
    }

    robot->motion_ready = 0;

    int64_t deadline;

    if (nv_serial_make_deadline(timeout_ms, &deadline) < 0) return -1;
    if (nv_dobot_queue_stop_until(robot, deadline) < 0) return -1;
    if (nv_dobot_queue_clear_until(robot, deadline) < 0) return -1;

    robot->motion_ready = 1;

    return 0;
}

static int check_alarms_until(nv_dobot_t *robot, int64_t deadline) {
    nv_alarms_t alarms;

    if (nv_dobot_get_alarms_until(robot, &alarms, deadline) < 0) {
        return -1;
    }

    for (unsigned int i = 0; i < NV_ALARM_COUNT; i++) {
        if (nv_alarms_is_active(&alarms, i) == 1) {
            errno = ECANCELED;
            return -1;
        }
    }

    return 0;
}

static int motion_execute(nv_dobot_t *robot, int is_home, nv_ptp_mode_t mode, const nv_ptp_target_t *target,
                          int timeout_ms) {
    if (robot == NULL || timeout_ms <= 0) {
        errno = EINVAL;
        return -1;
    }

    if (!is_home) {
        if (target == NULL || !isfinite(target->x) || !isfinite(target->y) || !isfinite(target->z) ||
            !isfinite(target->r)) {

            errno = EINVAL;
            return -1;
        }
    }

    if (!robot->communication_ok) {
        robot->motion_ready = 0;
        errno = EIO;
        return -1;
    }

    if (!robot->motion_ready) {
        errno = EPERM;
        return -1;
    }

    int64_t deadline;

    if (nv_serial_make_deadline(timeout_ms, &deadline) < 0) {
        return -1;
    }

    robot->motion_ready = 0;

    uint64_t initial_index;
    uint64_t target_index;

    int stop_needed = 0;

    if (check_alarms_until(robot, deadline) < 0) goto error;

    if (nv_dobot_queue_get_index_until(robot, &initial_index, deadline) < 0) {
        goto error;
    }

    if (is_home) {
        if (nv_dobot_home_enqueue_until(robot, &target_index, deadline) < 0) {
            goto error;
        }
    } else {
        if (nv_dobot_ptp_enqueue_until(robot, mode, target, &target_index, deadline) < 0) {
            goto error;
        }
    }

    if (target_index <= initial_index) {
        errno = EPROTO;
        goto error;
    }

    stop_needed = 1;

    if (nv_dobot_queue_start_until(robot, deadline) < 0) {
        goto error;
    }

    if (nv_dobot_queue_wait_until(robot, target_index, deadline) < 0) {
        goto error;
    }

    if (nv_dobot_queue_stop_until(robot, deadline) < 0) {
        goto error;
    }

    stop_needed = 0;

    if (check_alarms_until(robot, deadline) < 0) goto error;

    if (nv_serial_remaining_ms(deadline) < 0) goto error;

    robot->motion_ready = 1;

    return 0;

error: {
    int saved_errno = errno;

    if (stop_needed && robot->communication_ok) {
        // Best-effort stop using a separate timeout.
        (void)nv_dobot_queue_stop(robot);
    }

    robot->motion_ready = 0;

    errno = saved_errno;

    return -1;
}
}

int nv_dobot_home(nv_dobot_t *robot, int timeout_ms) {
    return motion_execute(robot, 1, NV_PTP_MODE_MOVJ, NULL, timeout_ms);
}

int nv_dobot_movj(nv_dobot_t *robot, const nv_ptp_target_t *target, int timeout_ms) {
    return motion_execute(robot, 0, NV_PTP_MODE_MOVJ, target, timeout_ms);
}

int nv_dobot_movl(nv_dobot_t *robot, const nv_ptp_target_t *target, int timeout_ms) {
    return motion_execute(robot, 0, NV_PTP_MODE_MOVL, target, timeout_ms);
}

int nv_dobot_jump(nv_dobot_t *robot, const nv_ptp_target_t *target, int timeout_ms) {
    return motion_execute(robot, 0, NV_PTP_MODE_JUMP, target, timeout_ms);
}

int nv_dobot_movl_relative(nv_dobot_t *robot, const nv_ptp_delta_t *delta, int timeout_ms) {
    if (delta == NULL) {
        errno = EINVAL;
        return -1;
    }

    nv_ptp_target_t target = {.x = delta->dx, .y = delta->dy, .z = delta->dz, .r = delta->dr};

    return motion_execute(robot, 0, NV_PTP_MODE_MOVL_RELATIVE, &target, timeout_ms);
}
