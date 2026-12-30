#include "device_internal.h"

#include <errno.h>

int nv_dobot_digital_output_set(nv_dobot_t *robot, unsigned int address, unsigned int level) {
    if (robot == NULL || address < 1 || address > 20 || level > 1) {
        errno = EINVAL;
        return -1;
    }

    const uint8_t params[2] = {(uint8_t)address, (uint8_t)level};

    return nv_dobot_exchange(robot, 0x83, 0x01, params, sizeof(params), NULL, 0);
}

int nv_dobot_io_set_mode(nv_dobot_t *robot, unsigned int address, nv_io_mode_t mode) {
    if (robot == NULL || address < 1u || address > 20u) {
        errno = EINVAL;
        return -1;
    }

    switch (mode) {
    case NV_IO_MODE_DUMMY:
    case NV_IO_MODE_PWM:
    case NV_IO_MODE_DO:
    case NV_IO_MODE_DI:
    case NV_IO_MODE_ADC:
        break;

    default:
        errno = EINVAL;
        return -1;
    }

    uint8_t params[2] = {(uint8_t)address, (uint8_t)mode};

    return nv_dobot_exchange(robot, 0x82, 0x01, params, sizeof(params), NULL, 0);
}
