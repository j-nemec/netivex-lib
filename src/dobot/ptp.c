#include "device_internal.h"
#include "serialization.h"

#include <errno.h>
#include <math.h>

int nv_dobot_ptp_get_common_params(nv_dobot_t *robot, nv_ptp_common_params_t *params) {
    if (robot == NULL || params == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint8_t response[8];

    if (nv_dobot_exchange(robot, 0x53, 0x00, NULL, 0, response, sizeof(response)) < 0) {
        return -1;
    }

    nv_ptp_common_params_t result = {.velocity_percent = nv_decode_f32_le(response),

                                     .acceleration_percent = nv_decode_f32_le(response + 4)};

    if (!isfinite(result.velocity_percent) || !isfinite(result.acceleration_percent)) {
        nv_dobot_invalidate_communication(robot);
        errno = EPROTO;
        return -1;
    }

    *params = result;

    return 0;
}

int nv_dobot_ptp_set_common_params(nv_dobot_t *robot, const nv_ptp_common_params_t *params) {
    if (robot == NULL || params == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (!isfinite(params->velocity_percent) || !isfinite(params->acceleration_percent) ||
        params->velocity_percent < 1.0f || params->velocity_percent > 100.0f || params->acceleration_percent < 1.0f ||
        params->acceleration_percent > 100.0f) {

        errno = EINVAL;
        return -1;
    }

    uint8_t data[8];

    nv_encode_f32_le(data, params->velocity_percent);

    nv_encode_f32_le(data + 4, params->acceleration_percent);

    return nv_dobot_exchange(robot, 0x53, 0x01, data, sizeof(data), NULL, 0);
}

int nv_dobot_ptp_enqueue_until(nv_dobot_t *robot, nv_ptp_mode_t mode, const nv_ptp_target_t *target, uint64_t *index,
                               int64_t deadline) {
    if (robot == NULL || target == NULL || index == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (mode != NV_PTP_MODE_JUMP && mode != NV_PTP_MODE_MOVJ && mode != NV_PTP_MODE_MOVL &&
        mode != NV_PTP_MODE_MOVL_RELATIVE) {
        errno = EINVAL;
        return -1;
    }

    if (!isfinite(target->x) || !isfinite(target->y) || !isfinite(target->z) || !isfinite(target->r)) {
        errno = EINVAL;
        return -1;
    }

    uint8_t params[17];
    uint8_t response[8];

    params[0] = (uint8_t)mode;

    nv_encode_f32_le(params + 1, target->x);
    nv_encode_f32_le(params + 5, target->y);
    nv_encode_f32_le(params + 9, target->z);
    nv_encode_f32_le(params + 13, target->r);

    if (nv_dobot_exchange_until(robot, 0x54, 0x03, params, sizeof(params), response, sizeof(response), deadline) < 0) {
        return -1;
    }

    *index = nv_decode_u64_le(response);

    return 0;
}

static int ptp_enqueue(nv_dobot_t *robot, nv_ptp_mode_t mode, const nv_ptp_target_t *target, uint64_t *index) {
    if (robot == NULL || target == NULL || index == NULL) {
        errno = EINVAL;
        return -1;
    }

    int64_t deadline;

    if (nv_serial_make_deadline(robot->timeout_ms, &deadline) < 0) {
        return -1;
    }

    return nv_dobot_ptp_enqueue_until(robot, mode, target, index, deadline);
}

int nv_dobot_movj_enqueue(nv_dobot_t *robot, const nv_ptp_target_t *target, uint64_t *index) {
    return ptp_enqueue(robot, 0x01, target, index);
}

int nv_dobot_movl_enqueue(nv_dobot_t *robot, const nv_ptp_target_t *target, uint64_t *index) {
    return ptp_enqueue(robot, 0x02, target, index);
}

int nv_dobot_ptp_get_jump_params(nv_dobot_t *robot, nv_ptp_jump_params_t *params) {
    if (robot == NULL || params == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint8_t response[8];

    if (nv_dobot_exchange(robot, 0x52, 0x00, NULL, 0, response, sizeof(response)) < 0) {
        return -1;
    }

    nv_ptp_jump_params_t result = {.jump_height_mm = nv_decode_f32_le(response),
                                   .z_limit_mm = nv_decode_f32_le(response + 4)};

    if (!isfinite(result.jump_height_mm) || !isfinite(result.z_limit_mm)) {
        nv_dobot_invalidate_communication(robot);
        errno = EPROTO;
        return -1;
    }

    *params = result;

    return 0;
}

int nv_dobot_ptp_set_jump_params(nv_dobot_t *robot, const nv_ptp_jump_params_t *params) {
    if (robot == NULL || params == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (!isfinite(params->jump_height_mm) || !isfinite(params->z_limit_mm) || params->jump_height_mm < 0.0f) {
        errno = EINVAL;
        return -1;
    }

    uint8_t data[8];

    nv_encode_f32_le(data, params->jump_height_mm);
    nv_encode_f32_le(data + 4, params->z_limit_mm);

    return nv_dobot_exchange(robot, 0x52, 0x01, data, sizeof(data), NULL, 0);
}

int nv_dobot_jump_enqueue(nv_dobot_t *robot, const nv_ptp_target_t *target, uint64_t *index) {
    return ptp_enqueue(robot, 0x00, target, index);
}

int nv_dobot_movl_relative_enqueue(nv_dobot_t *robot, const nv_ptp_delta_t *delta, uint64_t *index) {
    if (delta == NULL) {
        errno = EINVAL;
        return -1;
    }

    nv_ptp_target_t wire_target = {.x = delta->dx, .y = delta->dy, .z = delta->dz, .r = delta->dr};

    return ptp_enqueue(robot, 0x07, &wire_target, index);
}

int nv_dobot_ptp_get_joint_params(nv_dobot_t *robot, nv_ptp_joint_params_t *params) {
    if (robot == NULL || params == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint8_t response[32];

    if (nv_dobot_exchange(robot, 0x50, 0x00, NULL, 0, response, sizeof(response)) < 0) {
        return -1;
    }

    nv_ptp_joint_params_t result;

    for (size_t i = 0; i < 4; i++) {
        result.velocity[i] = nv_decode_f32_le(response + i * 4);

        result.acceleration[i] = nv_decode_f32_le(response + 16 + i * 4);

        if (!isfinite(result.velocity[i]) || !isfinite(result.acceleration[i])) {
            nv_dobot_invalidate_communication(robot);
            errno = EPROTO;
            return -1;
        }
    }

    *params = result;

    return 0;
}

int nv_dobot_ptp_set_joint_params(nv_dobot_t *robot, const nv_ptp_joint_params_t *params) {
    if (robot == NULL || params == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint8_t data[32];

    for (size_t i = 0; i < 4; i++) {
        if (!isfinite(params->velocity[i]) || !isfinite(params->acceleration[i]) || params->velocity[i] <= 0.0f ||
            params->acceleration[i] <= 0.0f) {

            errno = EINVAL;
            return -1;
        }

        nv_encode_f32_le(data + i * 4, params->velocity[i]);
        nv_encode_f32_le(data + 16 + i * 4, params->acceleration[i]);
    }

    return nv_dobot_exchange(robot, 0x50, 0x01, data, sizeof(data), NULL, 0);
}

static int coordinate_params_finite(const nv_ptp_coordinate_params_t *params) {
    return isfinite(params->xyz_velocity) && isfinite(params->r_velocity) && isfinite(params->xyz_acceleration) &&
           isfinite(params->r_acceleration);
}

int nv_dobot_ptp_get_coordinate_params(nv_dobot_t *robot, nv_ptp_coordinate_params_t *params) {
    if (robot == NULL || params == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint8_t response[16];

    if (nv_dobot_exchange(robot, 0x51, 0x00, NULL, 0, response, sizeof(response)) < 0) {
        return -1;
    }

    nv_ptp_coordinate_params_t result = {.xyz_velocity = nv_decode_f32_le(response),

                                         .r_velocity = nv_decode_f32_le(response + 4),

                                         .xyz_acceleration = nv_decode_f32_le(response + 8),

                                         .r_acceleration = nv_decode_f32_le(response + 12)};

    if (!coordinate_params_finite(&result)) {
        nv_dobot_invalidate_communication(robot);
        errno = EPROTO;
        return -1;
    }

    *params = result;

    return 0;
}

int nv_dobot_ptp_set_coordinate_params(nv_dobot_t *robot, const nv_ptp_coordinate_params_t *params) {
    if (robot == NULL || params == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (!coordinate_params_finite(params) || params->xyz_velocity <= 0.0f || params->r_velocity <= 0.0f ||
        params->xyz_acceleration <= 0.0f || params->r_acceleration <= 0.0f) {

        errno = EINVAL;
        return -1;
    }

    uint8_t data[16];

    nv_encode_f32_le(data, params->xyz_velocity);
    nv_encode_f32_le(data + 4, params->r_velocity);
    nv_encode_f32_le(data + 8, params->xyz_acceleration);
    nv_encode_f32_le(data + 12, params->r_acceleration);

    return nv_dobot_exchange(robot, 0x51, 0x01, data, sizeof(data), NULL, 0);
}
