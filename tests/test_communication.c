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
#include <poll.h>
#include <sys/wait.h>

static void assert_no_tx(int fd) {
    uint8_t byte;

    assert(read(fd, &byte, 1) == -1);
    assert(errno == EAGAIN || errno == EWOULDBLOCK);
}

static void assert_request(int fd) {
    const uint8_t expected[] = {0xAA, 0xAA, 0x02, 0xF6, 0x00, 0x0A};

    uint8_t actual[sizeof(expected)];
    size_t received = 0;

    while (received < sizeof(actual)) {
        ssize_t n = read(fd, actual + received, sizeof(actual) - received);

        assert(n > 0);
        received += (size_t)n;
    }

    assert(memcmp(actual, expected, sizeof(expected)) == 0);
}

static void test_failure(const char *name, const uint8_t *response, size_t response_length, int expected_errno) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 100, .communication_ok = 1};

    if (response_length > 0) {
        assert(write(pair[1], response, response_length) == (ssize_t)response_length);
    }

    uint64_t index = 123;

    // První požadavek musí selhat.
    assert(nv_dobot_queue_get_index(&robot, &index) == -1);
    assert(errno == expected_errno);

    // Výstupní hodnota se nesmí změnit.
    assert(index == 123);

    // Komunikace musí být označena jako neplatná.
    assert(robot.communication_ok == 0);

    // První požadavek byl skutečně odeslán.
    assert_request(pair[1]);

    // Žádné automatické opakování požadavku.
    assert_no_tx(pair[1]);

    // Další požadavek nesmí být odeslán.
    assert(nv_dobot_queue_get_index(&robot, &index) == -1);
    assert(errno == EIO);
    assert(index == 123);

    // Ani spuštění fronty nesmí projít.
    assert(nv_dobot_queue_start(&robot) == -1);
    assert(errno == EIO);

    // Zastavení přes neplatnou komunikaci
    // nesmí být označeno jako úspěšné.
    assert(nv_dobot_queue_force_stop(&robot) == -1);
    assert(errno == EIO);

    assert_no_tx(pair[1]);

    close(pair[0]);
    close(pair[1]);

    printf("[OK] %s\n", name);
}

static void test_lost_motion_ack(void) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 100, .communication_ok = 1};

    const nv_ptp_target_t target = {.x = 1.0f, .y = 2.0f, .z = 3.0f, .r = 4.0f};

    uint64_t index = 123;

    // Robot neodpoví na pohybový příkaz.
    assert(nv_dobot_movl_enqueue(&robot, &target, &index) == -1);

    assert(errno == ETIMEDOUT);
    assert(robot.communication_ok == 0);
    assert(index == 123);

    const uint8_t expected[] = {0xAA, 0xAA, 0x13, 0x54, 0x03, 0x02, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00,
                                0x00, 0x40, 0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x80, 0x40, 0x68};

    uint8_t actual[sizeof(expected)];
    size_t received = 0;

    while (received < sizeof(actual)) {
        ssize_t n = read(pair[1], actual + received, sizeof(actual) - received);
        assert(n > 0);
        received += (size_t)n;
    }

    assert(memcmp(actual, expected, sizeof(expected)) == 0);

    // Žádné automatické opakování pohybu.
    assert_no_tx(pair[1]);

    // Simulované opožděné potvrzení: index 42.
    const uint8_t late_ack[] = {0xAA, 0xAA, 0x0A, 0x54, 0x03, 0x2A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7F};

    assert(write(pair[1], late_ack, sizeof(late_ack)) == (ssize_t)sizeof(late_ack));

    // Ani opožděné potvrzení nesmí obnovit komunikaci.
    assert(nv_dobot_movl_enqueue(&robot, &target, &index) == -1);

    assert(errno == EIO);
    assert(robot.communication_ok == 0);
    assert(index == 123);

    assert_no_tx(pair[1]);

    close(pair[0]);
    close(pair[1]);

    puts("[OK] Lost motion acknowledgement");
}

static void test_disconnected_device(void) {
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    pid_t pid = fork();

    assert(pid >= 0);

    if (pid == 0) {
        // Potomek = simulovaný robot.
        close(pair[0]);

        struct pollfd pfd = {.fd = pair[1], .events = POLLIN};

        // Počká na požadavek knihovny.
        assert(poll(&pfd, 1, 1000) == 1);
        assert(pfd.revents & POLLIN);

        assert_request(pair[1]);

        // Ukončí spojení bez odpovědi.
        close(pair[1]);

        _exit(0);
    }

    // Rodič = Netivex.
    close(pair[1]);

    nv_dobot_t robot = {.serial = {.fd = pair[0]}, .timeout_ms = 2000, .communication_ok = 1};

    uint64_t index = 123;

    assert(nv_dobot_queue_get_index(&robot, &index) == -1);

    assert(errno == EIO);
    assert(robot.communication_ok == 0);
    assert(index == 123);

    // Další příkaz musí být odmítnut.
    assert(nv_dobot_queue_start(&robot) == -1);
    assert(errno == EIO);

    // Počkáme na ukončení potomka.
    int status;

    assert(waitpid(pid, &status, 0) == pid);
    assert(WIFEXITED(status));
    assert(WEXITSTATUS(status) == 0);

    close(pair[0]);

    puts("[OK] Device disconnected during transaction");
}

int main(void) {
    const uint8_t partial[] = {0xAA, 0xAA, 0x0A, 0xF6, 0x00, 0x01};
    const uint8_t bad_checksum[] = {0xAA, 0xAA, 0x0A, 0xF6, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08};
    const uint8_t bad_id[] = {0xAA, 0xAA, 0x0A, 0xF5, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A};
    const uint8_t bad_ctrl[] = {0xAA, 0xAA, 0x0A, 0xF6, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08};
    const uint8_t bad_length[] = {0xAA, 0xAA, 0x02, 0xF6, 0x00, 0x0A};

    test_failure("No response", NULL, 0, ETIMEDOUT);
    test_failure("Incomplete response", partial, sizeof(partial), ETIMEDOUT);
    test_failure("Invalid checksum", bad_checksum, sizeof(bad_checksum), EPROTO);
    test_failure("Unexpected command ID", bad_id, sizeof(bad_id), EPROTO);
    test_failure("Unexpected CTRL", bad_ctrl, sizeof(bad_ctrl), EPROTO);
    test_failure("Unexpected payload length", bad_length, sizeof(bad_length), EPROTO);
    test_lost_motion_ack();

    test_lost_motion_ack();
    test_disconnected_device();

    puts("\nNetivex: All communication failure tests passed.");

    return 0;
}
