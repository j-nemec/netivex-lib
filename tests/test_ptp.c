#include "device_internal.h"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <unistd.h>
#include <sys/socket.h>

static void test_ptp_frame(int (*enqueue)(nv_dobot_t *, const nv_ptp_target_t *, uint64_t *), uint8_t expected_mode,
                           uint8_t expected_checksum, const char *name) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 1000, .communication_ok = 1};

    const nv_ptp_target_t target = {.x = 1.0f, .y = 2.0f, .z = 3.0f, .r = 4.0f};

    const uint8_t response[] = {0xAA, 0xAA, 0x0A, 0x54, 0x03, 0x2A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7F};

    assert(write(pair[1], response, sizeof(response)) == (ssize_t)sizeof(response));

    uint64_t index = 0;

    //assert(nv_dobot_movj_enqueue(&robot, &target, &index) == 0);
    assert(enqueue(&robot, &target, &index) == 0);
    assert(index == 42);

    const uint8_t expected[] = {0xAA,
                                0xAA,
                                0x13,
                                0x54,
                                0x03,
                                expected_mode,
                                0x00,
                                0x00,
                                0x80,
                                0x3F,
                                0x00,
                                0x00,
                                0x00,
                                0x40,
                                0x00,
                                0x00,
                                0x40,
                                0x40,
                                0x00,
                                0x00,
                                0x80,
                                0x40,
                                expected_checksum};

    uint8_t actual[sizeof(expected)];
    size_t received = 0;

    while (received < sizeof(actual)) {
        ssize_t n = read(pair[1], actual + received, sizeof(actual) - received);
        assert(n > 0);
        received += (size_t)n;
    }

    assert(memcmp(actual, expected, sizeof(expected)) == 0);

    close(pair[0]);
    close(pair[1]);

    //puts("[OK] MOVJ frame and returned queue index");
    printf("[OK] %s frame and returned queue index\n", name);
}

static void test_invalid_target(void) {
    nv_dobot_t robot = {.serial = {.fd = -1}, .timeout_ms = 1000, .communication_ok = 1};

    nv_ptp_target_t target = {.x = NAN, .y = 2.0f, .z = 3.0f, .r = 4.0f};

    uint64_t index = 123;

    assert(nv_dobot_movj_enqueue(&robot, &target, &index) == -1);
    assert(errno == EINVAL);
    assert(index == 123);
    assert(robot.communication_ok == 1);

    target.x = INFINITY;

    assert(nv_dobot_movj_enqueue(&robot, &target, &index) == -1);

    assert(errno == EINVAL);
    assert(index == 123);

    puts("[OK] Invalid target rejected");
}

int main(void) {
    test_ptp_frame(nv_dobot_movj_enqueue, 0x01, 0x69, "MOVJ");

    test_ptp_frame(nv_dobot_movl_enqueue, 0x02, 0x68, "MOVL");

    test_invalid_target();

    puts("\nNetivex: All PTP tests passed.");

    return 0;
}
