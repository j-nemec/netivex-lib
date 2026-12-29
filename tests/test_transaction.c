#define _DEFAULT_SOURCE

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/socket.h>

#include "transaction.h"

int main(void)
{
    int pair[2];

    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) == 0);

    nv_serial_t host = { .fd = pair[0] };

    // Simulovaná odpověď robota: Queue index = 1
    const uint8_t reply[] = {
        0xAA, 0xAA, 0x0A,
        0xF6, 0x00,
        0x01, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x09
    };

    const uint8_t request[] = {
        0xAA, 0xAA, 0x02,
        0xF6, 0x00, 0x0A
    };

    uint8_t data[8];
    uint8_t actual[6];

    // Připravení odpovědi
    assert(write(pair[1], reply, sizeof(reply)) == (ssize_t)sizeof(reply));

    // Provedení transakce
    assert(nv_transaction(&host, 0xF6, 0x00, NULL, 0, data, sizeof(data), 8, 1000) == 0);
    assert(memcmp(data, reply + 5, 8) == 0);

    // Ověření vytvořeného požadavku
    assert(read(pair[1], actual, sizeof(actual)) == (ssize_t)sizeof(actual));
    assert(memcmp(actual, request, 6) == 0);

    puts("[OK] Transaction");

    const uint8_t wrong[] = {
        0xAA, 0xAA, 0x02,
        0x0A, 0x00, 0xF6
    };

    assert(write(pair[1], wrong, sizeof(wrong)) == (ssize_t)sizeof(wrong));
    assert(nv_transaction(&host, 0xF6, 0x00, NULL, 0, data, sizeof(data), 8, 1000) == -1);
    assert(errno == EPROTO);

    puts("[OK] Unexpected response rejected");

    close(pair[0]);
    close(pair[1]);

    return 0;
}

