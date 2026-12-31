#include "device_internal.h"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>

static const uint8_t stop_frame[] = {0xAA, 0xAA, 0x02, 0xF1, 0x01, 0x0E};
static const uint8_t clear_frame[] = {0xAA, 0xAA, 0x02, 0xF5, 0x01, 0x0A};
static const uint8_t start_frame[] = {0xAA, 0xAA, 0x02, 0xF0, 0x01, 0x0F};
static const uint8_t index_frame[] = {0xAA, 0xAA, 0x02, 0xF6, 0x00, 0x0A};

typedef enum { PREPARE_OK, STOP_TIMEOUT, CLEAR_TIMEOUT, RAW_QUEUE_COMMAND, COMMUNICATION_LOST } scenario_t;

typedef enum {
    HOME_SUCCESS,
    HOME_INITIAL_ALARM,
    HOME_INVALID_INDEX,
    HOME_MOVEMENT_ALARM,
    HOME_COMMUNICATION_LOST
} home_scenario_t;

static void wait_for_data(int fd) {
    struct pollfd pfd = {.fd = fd, .events = POLLIN};

    int result;

    do {
        result = poll(&pfd, 1, 5000);
    } while (result < 0 && errno == EINTR);

    assert(result > 0);
}

static void assert_tx(int fd, const uint8_t *expected) {
    uint8_t actual[6];
    size_t received = 0;

    while (received < sizeof(actual)) {
        wait_for_data(fd);

        ssize_t n = read(fd, actual + received, sizeof(actual) - received);

        if (n < 0 && errno == EINTR) continue;

        assert(n > 0);

        received += (size_t)n;
    }

    assert(memcmp(actual, expected, sizeof(actual)) == 0);
}

static void send_response(int fd, const uint8_t *frame) {
    assert(write(fd, frame, 6) == 6);
}

static void assert_no_more_commands(int fd) {
    uint8_t data;

    wait_for_data(fd);

    assert(read(fd, &data, 1) == 0);
}

static void simulate_dobot(int fd, scenario_t scenario) {
    assert_tx(fd, stop_frame);

    if (scenario == STOP_TIMEOUT) {
        assert_no_more_commands(fd);
        return;
    }

    send_response(fd, stop_frame);

    assert_tx(fd, clear_frame);

    if (scenario == CLEAR_TIMEOUT) {
        assert_no_more_commands(fd);
        return;
    }

    send_response(fd, clear_frame);

    if (scenario == RAW_QUEUE_COMMAND) {
        assert_tx(fd, start_frame);
        send_response(fd, start_frame);
    }

    if (scenario == COMMUNICATION_LOST) {
        assert_tx(fd, index_frame);

        // No response: simulate communication timeout.
    }

    assert_no_more_commands(fd);
}

static void test_scenario(scenario_t scenario) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    pid_t pid = fork();

    assert(pid >= 0);

    if (pid == 0) {
        close(pair[0]);

        simulate_dobot(pair[1], scenario);

        close(pair[1]);

        _exit(0);
    }

    close(pair[1]);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 500, .communication_ok = 1, .motion_ready = 0};

    int result = nv_dobot_motion_prepare(&robot, 2500);

    if (scenario == STOP_TIMEOUT || scenario == CLEAR_TIMEOUT) {

        assert(result == -1);
        assert(errno == ETIMEDOUT);
        assert(robot.motion_ready == 0);
        assert(robot.communication_ok == 0);

    } else {

        assert(result == 0);
        assert(robot.motion_ready == 1);
        assert(robot.communication_ok == 1);
    }

    if (scenario == RAW_QUEUE_COMMAND) {
        assert(nv_dobot_queue_start(&robot) == 0);
        assert(robot.motion_ready == 0);
        assert(robot.communication_ok == 1);
    }

    if (scenario == COMMUNICATION_LOST) {
        uint64_t index;

        assert(nv_dobot_queue_get_index(&robot, &index) == -1);

        assert(errno == ETIMEDOUT);
        assert(robot.communication_ok == 0);
        assert(robot.motion_ready == 0);
    }

    close(pair[0]);

    int status;

    assert(waitpid(pid, &status, 0) == pid);
    assert(WIFEXITED(status));
    assert(WEXITSTATUS(status) == 0);
}

static void test_invalid_arguments(void) {
    nv_dobot_t robot = {.serial = {.fd = -1}, .timeout_ms = 500, .communication_ok = 0, .motion_ready = 0};

    assert(nv_dobot_motion_prepare(NULL, 1000) == -1);
    assert(errno == EINVAL);

    assert(nv_dobot_motion_prepare(&robot, 0) == -1);
    assert(errno == EINVAL);

    assert(nv_dobot_motion_prepare(&robot, -1) == -1);
    assert(errno == EINVAL);
}

static size_t make_frame(uint8_t *frame, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t length) {
    assert(length <= 26);

    frame[0] = 0xAA;
    frame[1] = 0xAA;
    frame[2] = (uint8_t)(length + 2);
    frame[3] = id;
    frame[4] = ctrl;

    if (length > 0) {
        memcpy(frame + 5, params, length);
    }

    uint8_t checksum = 0;

    for (size_t i = 3; i < length + 5; i++) {
        checksum = (uint8_t)(checksum - frame[i]);
    }

    frame[length + 5] = checksum;

    return length + 6;
}

static void expect_packet(int fd, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t length) {
    uint8_t expected[32];
    uint8_t actual[32];

    size_t size = make_frame(expected, id, ctrl, params, length);

    size_t received = 0;

    while (received < size) {
        wait_for_data(fd);

        ssize_t n = read(fd, actual + received, size - received);

        if (n < 0 && errno == EINTR) continue;

        assert(n > 0);

        received += (size_t)n;
    }

    assert(memcmp(expected, actual, size) == 0);
}

static void reply_packet(int fd, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t length) {
    uint8_t frame[32];

    size_t size = make_frame(frame, id, ctrl, params, length);

    assert(write(fd, frame, size) == (ssize_t)size);
}

static void mock_alarms(int fd, int active) {
    uint8_t alarms[NV_ALARM_BYTES] = {0};

    if (active) alarms[0] = 1;

    expect_packet(fd, 0x14, 0x00, NULL, 0);

    reply_packet(fd, 0x14, 0x00, alarms, sizeof(alarms));
}

static void mock_index(int fd, uint8_t index) {
    uint8_t response[8] = {index};

    expect_packet(fd, 0xF6, 0x00, NULL, 0);

    reply_packet(fd, 0xF6, 0x00, response, sizeof(response));
}

static void simulate_home(int fd, home_scenario_t scenario) {
    // Motion preparation: STOP and CLEAR.
    assert_tx(fd, stop_frame);
    send_response(fd, stop_frame);

    assert_tx(fd, clear_frame);
    send_response(fd, clear_frame);

    // Check initial alarms.
    mock_alarms(fd, scenario == HOME_INITIAL_ALARM);

    if (scenario == HOME_INITIAL_ALARM) return;

    // Initial queue index.
    mock_index(fd, 10);

    // Enqueue HOME command.
    const uint8_t params[4] = {0};

    uint8_t index[8] = {scenario == HOME_INVALID_INDEX ? 10 : 11};

    expect_packet(fd, 0x1F, 0x03, params, sizeof(params));

    reply_packet(fd, 0x1F, 0x03, index, sizeof(index));

    if (scenario == HOME_INVALID_INDEX) return;

    // Start queue.
    assert_tx(fd, start_frame);
    send_response(fd, start_frame);

    // Communication lost during movement.
    if (scenario == HOME_COMMUNICATION_LOST) {
        expect_packet(fd, 0xF6, 0x00, NULL, 0);
        return;
    }

    // Target queue index reached.
    mock_index(fd, 11);

    // Alarm monitoring.
    mock_alarms(fd, scenario == HOME_MOVEMENT_ALARM);

    // Normal stop or best-effort stop after alarm.
    assert_tx(fd, stop_frame);
    send_response(fd, stop_frame);

    if (scenario == HOME_MOVEMENT_ALARM) return;

    // Final alarm verification.
    mock_alarms(fd, 0);
}

static void test_home_execution(home_scenario_t scenario) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    pid_t pid = fork();

    assert(pid >= 0);

    if (pid == 0) {
        close(pair[0]);

        simulate_home(pair[1], scenario);

        assert_no_more_commands(pair[1]);

        close(pair[1]);

        _exit(0);
    }

    close(pair[1]);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 500, .communication_ok = 1, .motion_ready = 0};

    assert(nv_dobot_motion_prepare(&robot, 2500) == 0);

    int result = nv_dobot_home(&robot, 2500);

    if (scenario == HOME_SUCCESS) {
        assert(result == 0);
        assert(robot.motion_ready == 1);
        assert(robot.communication_ok == 1);
    } else {
        assert(result == -1);

        switch (scenario) {
        case HOME_INITIAL_ALARM:
        case HOME_MOVEMENT_ALARM:
            assert(errno == ECANCELED);
            break;

        case HOME_INVALID_INDEX:
            assert(errno == EPROTO);
            break;

        case HOME_COMMUNICATION_LOST:
            assert(errno == ETIMEDOUT);
            break;

        default:
            assert(0);
        }

        assert(robot.motion_ready == 0);

        if (scenario == HOME_COMMUNICATION_LOST) {
            assert(robot.communication_ok == 0);
        } else {
            assert(robot.communication_ok == 1);
        }

        // Another movement must be rejected.
        assert(nv_dobot_home(&robot, 2500) == -1);

        assert(errno == (scenario == HOME_COMMUNICATION_LOST ? EIO : EPERM));
    }

    close(pair[0]);

    int status;

    assert(waitpid(pid, &status, 0) == pid);
    assert(WIFEXITED(status));
    assert(WEXITSTATUS(status) == 0);
}

static void simulate_ptp(int fd, uint8_t mode, uint8_t initial_index) {
    uint8_t target_index[8] = {(uint8_t)(initial_index + 1)};

    const uint8_t params[17] = {
        mode, 0x00, 0x00, 0x80, 0x3F, // X =  1.0
        0x00, 0x00, 0x00, 0xC0,       // Y = -2.0
        0x00, 0x00, 0x40, 0x40,       // Z =  3.0
        0x00, 0x00, 0x80, 0xC0        // R = -4.0
    };

    mock_alarms(fd, 0);
    mock_index(fd, initial_index);

    expect_packet(fd, 0x54, 0x03, params, sizeof(params));

    reply_packet(fd, 0x54, 0x03, target_index, sizeof(target_index));

    assert_tx(fd, start_frame);
    send_response(fd, start_frame);

    mock_index(fd, target_index[0]);
    mock_alarms(fd, 0);

    assert_tx(fd, stop_frame);
    send_response(fd, stop_frame);

    mock_alarms(fd, 0);
}

static void test_ptp_execution(void) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    pid_t pid = fork();

    assert(pid >= 0);

    if (pid == 0) {
        close(pair[0]);

        assert_tx(pair[1], stop_frame);
        send_response(pair[1], stop_frame);

        assert_tx(pair[1], clear_frame);
        send_response(pair[1], clear_frame);

        simulate_ptp(pair[1], 0x01, 20); // MOVJ
        simulate_ptp(pair[1], 0x02, 21); // MOVL
        simulate_ptp(pair[1], 0x00, 22); // JUMP
        simulate_ptp(pair[1], 0x07, 23); // RELATIVE

        assert_no_more_commands(pair[1]);

        close(pair[1]);

        _exit(0);
    }

    close(pair[1]);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 500, .communication_ok = 1, .motion_ready = 0};

    const nv_ptp_target_t target = {.x = 1.0f, .y = -2.0f, .z = 3.0f, .r = -4.0f};

    const nv_ptp_delta_t delta = {.dx = 1.0f, .dy = -2.0f, .dz = 3.0f, .dr = -4.0f};

    assert(nv_dobot_motion_prepare(&robot, 2500) == 0);

    // Invalid arguments must not affect motion readiness.
    assert(nv_dobot_movj(&robot, NULL, 2500) == -1);
    assert(errno == EINVAL);
    assert(robot.motion_ready == 1);

    assert(nv_dobot_movj(&robot, &target, 2500) == 0);
    assert(robot.motion_ready == 1);
    puts("[OK] High-level MOVJ");

    assert(nv_dobot_movl(&robot, &target, 2500) == 0);
    assert(robot.motion_ready == 1);
    puts("[OK] High-level MOVL");

    assert(nv_dobot_jump(&robot, &target, 2500) == 0);
    assert(robot.motion_ready == 1);
    puts("[OK] High-level JUMP");

    assert(nv_dobot_movl_relative(&robot, &delta, 2500) == 0);
    assert(robot.motion_ready == 1);
    puts("[OK] High-level relative MOVL");

    assert(robot.communication_ok == 1);

    close(pair[0]);

    int status;

    assert(waitpid(pid, &status, 0) == pid);
    assert(WIFEXITED(status));
    assert(WEXITSTATUS(status) == 0);
}

int main(void) {
    test_scenario(PREPARE_OK);
    puts("[OK] Motion preparation");

    test_scenario(STOP_TIMEOUT);
    puts("[OK] STOP timeout");

    test_scenario(CLEAR_TIMEOUT);
    puts("[OK] CLEAR timeout");

    test_scenario(RAW_QUEUE_COMMAND);
    puts("[OK] Raw queue command invalidation");

    test_scenario(COMMUNICATION_LOST);
    puts("[OK] Communication loss invalidation");

    test_invalid_arguments();
    puts("[OK] Invalid motion arguments rejected");

    test_home_execution(HOME_SUCCESS);
    puts("[OK] HOME execution");

    test_home_execution(HOME_INITIAL_ALARM);
    puts("[OK] HOME rejected due to initial alarm");

    test_home_execution(HOME_INVALID_INDEX);
    puts("[OK] HOME invalid queue index");

    test_home_execution(HOME_MOVEMENT_ALARM);
    puts("[OK] HOME movement alarm");

    test_home_execution(HOME_COMMUNICATION_LOST);
    puts("[OK] HOME communication lost");

    test_ptp_execution();

    puts("\nNetivex: All motion tests passed.");

    return 0;
}
