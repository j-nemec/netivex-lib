#include "device_internal.h"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/socket.h>

static void assert_tx(int fd, const uint8_t *expected, size_t length) {
    uint8_t actual[259];
    size_t received = 0;

    assert(length <= sizeof(actual));

    while (received < length) {
        ssize_t n = read(fd, actual + received, length - received);
        assert(n > 0);
        received += (size_t)n;
    }

    assert(memcmp(actual, expected, length) == 0);
}

static void test_digital_output(int (*set_output)(nv_dobot_t *, unsigned int, unsigned int)) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 1000, .communication_ok = 1};

    const uint8_t ack[] = {0xAA, 0xAA, 0x02, 0x83, 0x01, 0x7C};

    const uint8_t expected_high[] = {0xAA, 0xAA, 0x04, 0x83, 0x01, 0x0D, 0x01, 0x6E};

    const uint8_t expected_low[] = {0xAA, 0xAA, 0x04, 0x83, 0x01, 0x0D, 0x00, 0x6F};

    // HIGH
    assert(write(pair[1], ack, sizeof(ack)) == (ssize_t)sizeof(ack));
    assert(set_output(&robot, 13, 1) == 0);
    assert_tx(pair[1], expected_high, sizeof(expected_high));

    puts("[OK] EIO13 HIGH");

    // LOW
    assert(write(pair[1], ack, sizeof(ack)) == (ssize_t)sizeof(ack));
    assert(set_output(&robot, 13, 0) == 0);
    assert_tx(pair[1], expected_low, sizeof(expected_low));

    puts("[OK] EIO13 LOW");

    // INVALID ARGUMENTS
    assert(set_output(&robot, 0, 1) == -1);
    assert(errno == EINVAL);
    assert(set_output(&robot, 21, 1) == -1);
    assert(errno == EINVAL);

    assert(set_output(&robot, 13, 2) == -1);
    assert(errno == EINVAL);

    assert(robot.communication_ok == 1);

    uint8_t unexpected;

    assert(read(pair[1], &unexpected, 1) == -1);
    assert(errno == EAGAIN || errno == EWOULDBLOCK);

    puts("[OK] Invalid digital output arguments rejected");

    close(pair[0]);
    close(pair[1]);
}

static void test_io_set_mode(int (*set_mode)(nv_dobot_t *, unsigned int, nv_io_mode_t)) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 1000, .communication_ok = 1};

    const uint8_t ack[] = {0xAA, 0xAA, 0x02, 0x82, 0x01, 0x7D};

    const uint8_t expected[] = {0xAA, 0xAA, 0x04, 0x82, 0x01, 0x0D, 0x01, 0x6F};

    // Konfigurace EIO13 jako digitalniho vystupu
    assert(write(pair[1], ack, sizeof(ack)) == (ssize_t)sizeof(ack));
    assert(set_mode(&robot, 13, NV_IO_MODE_DO) == 0);
    assert_tx(pair[1], expected, sizeof(expected));

    puts("[OK] EIO13 configured as digital output");

    const uint8_t expected_adc[] = {0xAA, 0xAA, 0x04, 0x82, 0x01, 0x0F, 0x04, 0x6A};

    assert(write(pair[1], ack, sizeof(ack)) == (ssize_t)sizeof(ack));
    assert(set_mode(&robot, 15, NV_IO_MODE_ADC) == 0);
    assert_tx(pair[1], expected_adc, sizeof(expected_adc));

    puts("[OK] EIO15 configured as analog input");

    // Neplatna adresa
    assert(set_mode(&robot, 0, NV_IO_MODE_DO) == -1);
    assert(errno == EINVAL);
    assert(set_mode(&robot, 21, NV_IO_MODE_DO) == -1);
    assert(errno == EINVAL);

    // Neplatny rezim
    assert(set_mode(&robot, 13, (nv_io_mode_t)5) == -1);
    assert(errno == EINVAL);

    // Neplatny ukazatel
    assert(set_mode(NULL, 13, NV_IO_MODE_DO) == -1);
    assert(errno == EINVAL);

    // Komunikace musi zustat funkcni
    assert(robot.communication_ok == 1);

    // Zadny neplatny prikaz nesmi byt odeslan
    uint8_t unexpected;

    assert(read(pair[1], &unexpected, 1) == -1);
    assert(errno == EAGAIN || errno == EWOULDBLOCK);

    puts("[OK] Invalid I/O mode arguments rejected");

    close(pair[0]);
    close(pair[1]);
}

static void test_adc(int (*read_adc)(nv_dobot_t *, unsigned int, uint16_t *)) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 1000, .communication_ok = 1, .motion_ready = 1};

    const uint8_t expected[] = {0xAA, 0xAA, 0x03, 0x86, 0x00, 0x0F, 0x6B};
    const uint8_t response[] = {0xAA, 0xAA, 0x05, 0x86, 0x00, 0x0F, 0xFF, 0x0F, 0x5D};

    uint16_t value = 0;

    assert(write(pair[1], response, sizeof(response)) == (ssize_t)sizeof(response));
    assert(read_adc(&robot, 15, &value) == 0);

    assert(value == 4095u);

    assert_tx(pair[1], expected, sizeof(expected));
    assert(robot.motion_ready == 1);

    puts("[OK] EIO15 ADC reading");

    // Invalid arguments
    assert(read_adc(&robot, 0, &value) == -1);
    assert(errno == EINVAL);
    assert(read_adc(&robot, 15, NULL) == -1);
    assert(errno == EINVAL);
    assert(value == 4095u);
    assert(robot.communication_ok == 1);
    assert(robot.motion_ready == 1);

    puts("[OK] Invalid ADC arguments rejected");

    // Invalid ADC value: 4096
    const uint8_t invalid_response[] = {0xAA, 0xAA, 0x05, 0x86, 0x00, 0x0F, 0x00, 0x10, 0x5B};

    assert(write(pair[1], invalid_response, sizeof(invalid_response)) == (ssize_t)sizeof(invalid_response));
    assert(read_adc(&robot, 15, &value) == -1);

    assert(errno == EPROTO);
    assert(value == 4095u);
    assert(robot.communication_ok == 0);

    assert_tx(pair[1], expected, sizeof(expected));
    assert(robot.motion_ready == 0);

    puts("[OK] Invalid ADC response rejected");

    close(pair[0]);
    close(pair[1]);
}

int main(void) {
    puts("=== LOW-LEVEL I/O API ===");

    test_io_set_mode(nv_dobot_io_set_mode);
    test_digital_output(nv_dobot_digital_output_set);
    test_adc(nv_dobot_io_get_adc);

    puts("\n=== HIGH-LEVEL I/O API ===");

    test_io_set_mode(nv_dobot_pin_mode);
    test_digital_output(nv_dobot_digital_write);
    test_adc(nv_dobot_analog_read);

    puts("\nNetivex: All I/O tests passed.");

    return 0;
}
