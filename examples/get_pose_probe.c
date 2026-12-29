#include <stdio.h>
#include <math.h>

#include "serial.h"
#include "transaction.h"
#include "serialization.h"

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

    uint8_t response[32];

    if (nv_transaction(&serial, 0x0A, 0x00, NULL, 0, response, sizeof(response), 32, 2000) < 0) {
        perror("GetPose");
        nv_serial_close(&serial);
        return 1;
    }

    float pose[8];

    for (size_t i = 0; i < 8; i++) {
        pose[i] = nv_decode_f32_le(response + i * 4);
        if (!isfinite(pose[i])) {
            fprintf(stderr, "Invalid pose value\n");
            nv_serial_close(&serial);
            return 1;
        }
    }

    puts("\n=== NETIVEX - ROBOT POSE ===\n");

    printf("X  = %.3f mm\n", pose[0]);
    printf("Y  = %.3f mm\n", pose[1]);
    printf("Z  = %.3f mm\n", pose[2]);
    printf("R  = %.3f deg\n", pose[3]);

    printf("\nJ1 = %.3f deg\n", pose[4]);
    printf("J2 = %.3f deg\n", pose[5]);
    printf("J3 = %.3f deg\n", pose[6]);
    printf("J4 = %.3f deg\n", pose[7]);

    if (nv_serial_close(&serial) < 0) {
        perror("Serial close");
        return 1;
    }

    return 0;
}
