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

static void assert_tx(int fd, const uint8_t *expected) {
    uint8_t actual[6];
    size_t received = 0;

    while (received < sizeof(actual)) {
        ssize_t n = read(fd, actual + received, sizeof(actual) - received);
        assert(n > 0);
        received += (size_t)n;
    }

    assert(memcmp(actual, expected, sizeof(actual)) == 0);
}

static void test_queue_commands(void) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 1000, .communication_ok = 1};

    const struct {
        const char *name;
        int (*function)(nv_dobot_t *);
        uint8_t frame[6];
    } commands[] = {

        {"Queue START", nv_dobot_queue_start, {0xAA, 0xAA, 0x02, 0xF0, 0x01, 0x0F}},
        {"Queue STOP", nv_dobot_queue_stop, {0xAA, 0xAA, 0x02, 0xF1, 0x01, 0x0E}},
        {"Queue FORCE STOP", nv_dobot_queue_force_stop, {0xAA, 0xAA, 0x02, 0xF2, 0x01, 0x0D}},
        {"Queue CLEAR", nv_dobot_queue_clear, {0xAA, 0xAA, 0x02, 0xF5, 0x01, 0x0A}}};

    for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); i++) {
        assert(write(pair[1], commands[i].frame, sizeof(commands[i].frame)) == (ssize_t)sizeof(commands[i].frame));
        assert(commands[i].function(&robot) == 0);
        assert_tx(pair[1], commands[i].frame);

        printf("[OK] %s\n", commands[i].name);

        assert(commands[i].function(NULL) == -1);
        assert(errno == EINVAL);
    }

    assert(robot.communication_ok == 1);

    puts("[OK] Invalid queue arguments rejected");

    close(pair[0]);
    close(pair[1]);
}

int main(void) {
    test_queue_commands();

    puts("\nNetivex: All queue control tests passed.");

    return 0;
}
