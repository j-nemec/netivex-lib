#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "device_internal.h"
#include "serialization.h"

#include <errno.h>
#include <stddef.h>
#include <time.h>

int nv_dobot_queue_get_index_until(nv_dobot_t *robot, uint64_t *index, int64_t deadline) {
    if (robot == NULL || index == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint8_t response[8];

    if (nv_dobot_exchange_until(robot, 0xF6, 0x00, NULL, 0, response, sizeof(response), deadline) < 0) {
        return -1;
    }

    *index = nv_decode_u64_le(response);

    return 0;
}

int nv_dobot_queue_get_index(nv_dobot_t *robot, uint64_t *index) {
    if (robot == NULL || index == NULL) {
        errno = EINVAL;
        return -1;
    }

    int64_t deadline;

    if (nv_serial_make_deadline(robot->timeout_ms, &deadline) < 0) {
        return -1;
    }

    return nv_dobot_queue_get_index_until(robot, index, deadline);
}

static int queue_command_until(nv_dobot_t *robot, uint8_t id, int64_t deadline) {
    if (robot == NULL) {
        errno = EINVAL;
        return -1;
    }

    return nv_dobot_exchange_until(robot, id, 0x01, NULL, 0, NULL, 0, deadline);
}

static int queue_command(nv_dobot_t *robot, uint8_t id) {
    if (robot == NULL) {
        errno = EINVAL;
        return -1;
    }

    int64_t deadline;

    if (nv_serial_make_deadline(robot->timeout_ms, &deadline) < 0) return -1;

    return queue_command_until(robot, id, deadline);
}

int nv_dobot_queue_start(nv_dobot_t *robot) {
    return queue_command(robot, 0xF0);
}

int nv_dobot_queue_stop(nv_dobot_t *robot) {
    return queue_command(robot, 0xF1);
}

int nv_dobot_queue_force_stop(nv_dobot_t *robot) {
    return queue_command(robot, 0xF2);
}

int nv_dobot_queue_clear(nv_dobot_t *robot) {
    return queue_command(robot, 0xF5);
}

int nv_dobot_queue_wait(nv_dobot_t *robot, uint64_t target_index, int timeout_ms) {
    if (robot == NULL || timeout_ms <= 0) {
        errno = EINVAL;
        return -1;
    }

    int64_t deadline;

    if (nv_serial_make_deadline(timeout_ms, &deadline) < 0) return -1;

    return nv_dobot_queue_wait_until(robot, target_index, deadline);
}

int nv_dobot_queue_wait_until(nv_dobot_t *robot, uint64_t target_index, int64_t deadline) {
    if (robot == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint64_t previous_index = 0;
    int have_previous = 0;

    for (;;) {
        uint64_t current_index;
        nv_alarms_t alarms;

        if (nv_dobot_queue_get_index_until(robot, &current_index, deadline) < 0) {
            return -1;
        }

        if (nv_dobot_get_alarms_until(robot, &alarms, deadline) < 0) {
            return -1;
        }

        for (unsigned int i = 0; i < NV_ALARM_COUNT; i++) {

            if (nv_alarms_is_active(&alarms, i) == 1) {
                errno = ECANCELED;
                return -1;
            }
        }

        if (current_index > target_index || (have_previous && current_index < previous_index)) {
            errno = EPROTO;
            return -1;
        }

        int remaining = nv_serial_remaining_ms(deadline);

        if (remaining < 0) return -1;

        if (current_index == target_index) return 0;

        previous_index = current_index;
        have_previous = 1;

        int pause_ms = remaining < 200 ? remaining : 200;

        struct timespec pause = {.tv_sec = pause_ms / 1000, .tv_nsec = (pause_ms % 1000) * 1000000L};

        if (nanosleep(&pause, NULL) < 0 && errno != EINTR) return -1;
    }
}

int nv_dobot_queue_start_until(nv_dobot_t *robot, int64_t deadline) {
    return queue_command_until(robot, 0xF0, deadline);
}

int nv_dobot_queue_stop_until(nv_dobot_t *robot, int64_t deadline) {
    return queue_command_until(robot, 0xF1, deadline);
}

int nv_dobot_queue_clear_until(nv_dobot_t *robot, int64_t deadline) {
    return queue_command_until(robot, 0xF5, deadline);
}
