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

static void test_suction(void) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 1000, .communication_ok = 1, .motion_ready = 1};

    nv_suction_state_t state;

    // ========================================
    // GET
    // ========================================

    const uint8_t get_response[] = {0xAA, 0xAA, 0x04, 0x3E, 0x00, 0x01, 0x01, 0xC0};

    assert(write(pair[1], get_response, sizeof(get_response)) == (ssize_t)sizeof(get_response));
    assert(nv_dobot_suction_get(&robot, &state) == 0);
    assert(state.enabled == 1);
    assert(state.sucking == 1);

    const uint8_t expected_get[] = {0xAA, 0xAA, 0x02, 0x3E, 0x00, 0xC2};

    assert_tx(pair[1], expected_get, sizeof(expected_get));
    puts("[OK] Suction GET");

    // ========================================
    // SET ON, OFF, DISABLE
    // ========================================

    const uint8_t ack[] = {0xAA, 0xAA, 0x02, 0x3E, 0x01, 0xC1};

    const nv_suction_state_t states[] = {
        {.enabled = 1, .sucking = 1}, {.enabled = 1, .sucking = 0}, {.enabled = 0, .sucking = 0}};

    const uint8_t expected[][8] = {{0xAA, 0xAA, 0x04, 0x3E, 0x01, 0x01, 0x01, 0xBF},
                                   {0xAA, 0xAA, 0x04, 0x3E, 0x01, 0x01, 0x00, 0xC0},
                                   {0xAA, 0xAA, 0x04, 0x3E, 0x01, 0x00, 0x00, 0xC1}};

    const char *names[] = {"ON", "OFF", "DISABLE"};

    for (size_t i = 0; i < 3; i++) {
        assert(write(pair[1], ack, sizeof(ack)) == (ssize_t)sizeof(ack));
        assert(nv_dobot_suction_set(&robot, &states[i]) == 0);
        assert_tx(pair[1], expected[i], sizeof(expected[i]));

        printf("[OK] Suction SET %s\n", names[i]);
    }

    int (*const actions[])(nv_dobot_t *) = {nv_dobot_suction_on, nv_dobot_suction_off, nv_dobot_suction_disable};

    for (size_t i = 0; i < 3; i++) {
        assert(write(pair[1], ack, sizeof(ack)) == (ssize_t)sizeof(ack));

        assert(actions[i](&robot) == 0);

        assert_tx(pair[1], expected[i], sizeof(expected[i]));

        printf("[OK] High-level suction %s\n", names[i]);

        assert(actions[i](NULL) == -1);
        assert(errno == EINVAL);
    }

    // ========================================
    // INVALID ARGUMENTS
    // ========================================

    state.enabled = 0;
    state.sucking = 1;

    assert(nv_dobot_suction_set(&robot, &state) == -1);
    assert(errno == EINVAL);
    assert(robot.communication_ok == 1);

    state.enabled = 2;
    state.sucking = 0;

    assert(nv_dobot_suction_set(&robot, &state) == -1);
    assert(errno == EINVAL);
    assert(robot.communication_ok == 1);

    uint8_t unexpected;

    assert(read(pair[1], &unexpected, 1) == -1);
    assert(errno == EAGAIN || errno == EWOULDBLOCK);

    puts("[OK] Invalid suction state rejected");

    // ========================================
    // INVALID RESPONSE
    // ========================================

    const uint8_t invalid_response[] = {0xAA, 0xAA, 0x04, 0x3E, 0x00, 0x02, 0x01, 0xBF};

    state.enabled = 1;
    state.sucking = 0;

    assert(write(pair[1], invalid_response, sizeof(invalid_response)) == (ssize_t)sizeof(invalid_response));
    assert(nv_dobot_suction_get(&robot, &state) == -1);
    assert(errno == EPROTO);
    assert(robot.communication_ok == 0);

    assert(state.enabled == 1);
    assert(state.sucking == 0);

    assert_tx(pair[1], expected_get, sizeof(expected_get));
    assert(robot.communication_ok == 0);
    assert(robot.motion_ready == 0);

    puts("[OK] Invalid suction response rejected");

    close(pair[0]);
    close(pair[1]);
}

int main(void) {
    test_suction();

    puts("\nNetivex: All suction tests passed.");

    return 0;
}
