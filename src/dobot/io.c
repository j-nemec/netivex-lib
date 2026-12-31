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

int nv_dobot_io_get_adc(nv_dobot_t *robot, unsigned int address, uint16_t *value) {
    if (robot == NULL || value == NULL || address < 1u || address > 20u) {
        errno = EINVAL;
        return -1;
    }

    uint8_t param = (uint8_t)address;
    uint8_t response[3];

    if (nv_dobot_exchange(robot, 0x86, 0x00, &param, sizeof(param), response, sizeof(response)) < 0) {
        return -1;
    }

    // Decode uint16_t Little Endian
    uint16_t raw = (uint16_t)(response[1] | ((uint16_t)response[2] << 8));

    // Validate returned address and ADC range
    if (response[0] != (uint8_t)address || raw > 4095u) {
        nv_dobot_invalidate_communication(robot);
        errno = EPROTO;
        return -1;
    }

    *value = raw;

    return 0;
}

int nv_dobot_pin_mode(nv_dobot_t *robot, unsigned int pin, nv_io_mode_t mode) {
    return nv_dobot_io_set_mode(robot, pin, mode);
}

int nv_dobot_digital_write(nv_dobot_t *robot, unsigned int pin, unsigned int value) {
    return nv_dobot_digital_output_set(robot, pin, value);
}

int nv_dobot_analog_read(nv_dobot_t *robot, unsigned int pin, uint16_t *value) {
    return nv_dobot_io_get_adc(robot, pin, value);
}
