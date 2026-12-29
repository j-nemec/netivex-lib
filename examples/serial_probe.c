#include <stdio.h>

#include "serial.h"

int main(int argc, char *argv[]) {
    if (argc != 2) {
        fprintf(stderr, "Usage: %s <serial-device>\n", argv[0]);
        return 1;
    }

    nv_serial_t serial = NV_SERIAL_INIT;

    if (nv_serial_open(&serial, argv[1]) < 0) {
        perror("Serial open");
        return 1;
    }

    puts("[OK] Serial port opened");
    puts("[OK] Serial port configured");

    printf("File descriptor: %d\n", serial.fd);

    if (nv_serial_close(&serial) < 0) {
        perror("Serial close");
        return 1;
    }

    puts("[OK] Serial port closed");

    return 0;
}
