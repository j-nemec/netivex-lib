#include "device_internal.h"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
#include <sys/socket.h>

typedef struct {
    uint8_t index;
    int active_alarm;
} mock_sample_t;


static void send_index(int fd, uint8_t index) {
    uint8_t frame[14] = {
        0xAA, 0xAA, 0x0A, 0xF6, 0x00
    };

    frame[5] = index;

    frame[13] = (uint8_t)(0u - (0xF6u + index));

    assert(write(fd, frame, sizeof(frame)) == (ssize_t)sizeof(frame));
}


static void send_alarms(int fd, int active_alarm) {
    uint8_t frame[22] = {
        0xAA, 0xAA, 0x12, 0x14, 0x00
    };

    if (active_alarm) {

        /* Alarm 67: byte 8, bit 3. */

        frame[13] = 0x08;
        frame[21] = 0xE4;

    } else {

        frame[21] = 0xEC;
    }

    assert(write(fd, frame, sizeof(frame)) == (ssize_t)sizeof(frame));
}


static void run_test(const char *name, const mock_sample_t *samples, size_t sample_count, int timeout_ms, int expected_errno) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_dobot_t robot = {
        .serial = {
            .fd = pair[0]
        },
        .timeout_ms = 1000,
        .communication_ok = 1
    };

    for (size_t i = 0; i < sample_count; i++) {
        send_index(pair[1], samples[i].index);
        send_alarms(pair[1], samples[i].active_alarm);
    }

    int result = nv_dobot_queue_wait(&robot, 2, timeout_ms);
    int saved_errno = errno;

    if (expected_errno == 0) {
        assert(result == 0);
    } else {
        assert(result == -1);
        assert(saved_errno == expected_errno);
    }

    close(pair[0]);
    close(pair[1]);

    printf("[OK] %s\n", name);
}


int main(void) {
    const mock_sample_t reached[] = {
        {2, 0}
    };

    run_test("Target index reached", reached, 1, 2000, 0);

    const mock_sample_t progress[] = {
        {1, 0},
        {2, 0}
    };

    run_test("Queue progress", progress, 2, 2000, 0);

    const mock_sample_t alarm[] = {
        {2, 1}
    };

    run_test("Active alarm detected", alarm, 1, 2000, ECANCELED);

    const mock_sample_t exceeded[] = {
        {3, 0}
    };

    run_test("Target index exceeded", exceeded, 1, 2000, EPROTO);

    const mock_sample_t regression[] = {
        {1, 0},
        {0, 0}
    };

    run_test("Queue index regression", regression, 2, 2000, EPROTO);
    run_test("Communication timeout", NULL, 0, 50, ETIMEDOUT);

    const mock_sample_t unfinished[] = {
        {1, 0}
    };

    run_test("Overall wait timeout", unfinished, 1, 50, ETIMEDOUT);

    puts("\nNetivex: All queue wait tests passed.");

    return 0;
}
