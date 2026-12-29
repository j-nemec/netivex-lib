#define _DEFAULT_SOURCE

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/socket.h>

#include "serial.h"

int main(void)
{
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_serial_t a = { .fd = pair[0] };
    nv_serial_t b = { .fd = pair[1] };

    const uint8_t tx[] = {
        0xAA, 0xAA, 0x02,
        0x0A, 0x00, 0xF6
    };

    uint8_t rx[sizeof(tx)] = {0};

    int64_t deadline;

    assert(nv_serial_make_deadline(1000, &deadline) == 0);
    assert(nv_serial_write_all(&a, tx, sizeof(tx), deadline) == 0);
    assert(nv_serial_read_exact(&b, rx, sizeof(rx), deadline) == 0);
    assert(memcmp(tx, rx, sizeof(tx)) == 0);

    puts("[OK] Write and read");

    // Test neúplného přenosu a timeoutu
    uint8_t part[4] = {0};

    assert(nv_serial_make_deadline(1000, &deadline) == 0);
    assert(nv_serial_write_all(&a, tx, 2, deadline) == 0);
    assert(nv_serial_make_deadline(30, &deadline) == 0);
    assert(nv_serial_read_exact(&b, part, sizeof(part), deadline) == -1);
    assert(errno == ETIMEDOUT);
    assert(memcmp(tx, part, 2) == 0);

    puts("[OK] Partial read and timeout");

    assert(close(a.fd) == 0);
    assert(close(b.fd) == 0);

    puts("Netivex: All transport tests passed.");

    return 0;
}
