#include "transaction.h"
#include "protocol.h"

#include <errno.h>
#include <string.h>

int nv_transaction_until(
    const nv_serial_t *serial, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length, uint8_t *response, size_t response_capacity, size_t expected_response_length, int64_t deadline) {
    // Kontrola výstupního bufferu
    if (expected_response_length > NV_MAX_PARAMS_SIZE || expected_response_length > response_capacity || (expected_response_length > 0 && response == NULL)) {
        errno = EINVAL;
        return -1;
    }

    uint8_t tx[NV_FRAME_MAX_SIZE];
    uint8_t rx[NV_FRAME_MAX_SIZE];

    // Sestavení požadavku
    size_t tx_length = nv_frame_encode(
        id, ctrl,
        params, params_length,
        tx, sizeof(tx)
    );

    if (tx_length == 0) {
        errno = EINVAL;
        return -1;
    }

    // Společný časový limit celé transakce
    //int64_t deadline;
    //if (nv_serial_make_deadline(timeout_ms, &deadline) < 0) return -1;

    // Odeslání požadavku
    if (nv_serial_write_all(serial, tx, tx_length, deadline) < 0) return -1;

    // Příjem prvních tří bajtů
    if (nv_serial_read_exact(serial, rx, 3, deadline) < 0) return -1;

    // Kontrola hlavičky a LEN
    if (rx[0] != NV_FRAME_HEADER || rx[1] != NV_FRAME_HEADER || rx[2] < 2) {
        errno = EPROTO;
        return -1;
    }

    // Výpočet celkové délky odpovědi
    size_t rx_length = (size_t)rx[2] + 4;

    // Příjem zbývajících bajtů
    if (nv_serial_read_exact(serial, rx + 3, rx_length - 3, deadline) < 0) return -1;

    // Dekódování odpovědi
    nv_frame_view_t decoded;

    if (nv_frame_decode(rx, rx_length, &decoded) == 0 || decoded.id != id || decoded.ctrl != ctrl || decoded.params_length != expected_response_length) {
        errno = EPROTO;
        return -1;
    }

    // Kopírování parametrů odpovědi
    if (expected_response_length > 0) {
        memcpy(response, decoded.params, expected_response_length);
    }

    return 0;
}

int nv_transaction(
    const nv_serial_t *serial, uint8_t id, uint8_t ctrl, const uint8_t *params, size_t params_length, uint8_t *response, size_t response_capacity, size_t expected_response_length, int timeout_ms) {

    int64_t deadline;

    if (nv_serial_make_deadline(timeout_ms, &deadline) < 0) return -1;

    return nv_transaction_until(
        serial,
        id,
        ctrl,
        params,
        params_length,
        response,
        response_capacity,
        expected_response_length,
        deadline
    );
}
