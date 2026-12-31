#include "device_internal.h"
#include "serialization.h"

#include <errno.h>
#include <math.h>

int nv_dobot_get_pose(nv_dobot_t *robot, nv_pose_t *pose) {
    if (robot == NULL || pose == NULL) {
        errno = EINVAL;
        return -1;
    }

    uint8_t response[32];

    if (nv_dobot_exchange(robot, 0x0A, 0x00, NULL, 0, response, sizeof(response)) < 0) return -1;

    float values[8];

    for (size_t i = 0; i < 8; i++) {
        values[i] = nv_decode_f32_le(response + i * 4);

        if (!isfinite(values[i])) {
            nv_dobot_invalidate_communication(robot);
            errno = EPROTO;
            return -1;
        }
    }

    *pose = (nv_pose_t){.x = values[0],
                        .y = values[1],
                        .z = values[2],
                        .r = values[3],
                        .j1 = values[4],
                        .j2 = values[5],
                        .j3 = values[6],
                        .j4 = values[7]};

    return 0;
}
