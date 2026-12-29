#ifndef NETIVEX_SERIAL_H

#include <stdint.h>
#include <stddef.h>

#define NETIVEX_SERIAL_H

typedef struct {
    int fd;
} nv_serial_t;

#define NV_SERIAL_INIT { .fd = -1 }

int nv_serial_open(nv_serial_t *serial, const char *device);
int nv_serial_close(nv_serial_t *serial);
int nv_serial_make_deadline(int timeout_ms, int64_t *deadline);
int nv_serial_write_all(const nv_serial_t *serial, const uint8_t *data, size_t length, int64_t deadline);
int nv_serial_read_exact(const nv_serial_t *serial, uint8_t *data, size_t length, int64_t deadline);
int nv_serial_remaining_ms(int64_t deadline);

#endif
