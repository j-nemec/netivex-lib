#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "netivex.h"

#define OUTPUT_ADDRESS 13u

int main(void) {
    nv_dobot_t *robot = NULL;

    char input[32];

    printf("=== NETIVEX - DIGITAL OUTPUT TEST ===\n\n");

    printf("Output: EIO%u\n", OUTPUT_ADDRESS);
    printf("Test sequence: LOW -> HIGH -> LOW\n");
    printf("Verify output configuration and connected load.\n");
    printf("Type ANO to confirm: ");

    fflush(stdout);

    if (fgets(input, sizeof(input), stdin) == NULL || strcmp(input, "ANO\n") != 0) {
        printf("Test cancelled.\n");
        return 0;
    }

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("Open robot");
        return 1;
    }

    if (nv_dobot_io_set_mode(robot, OUTPUT_ADDRESS, NV_IO_MODE_DO) < 0) {
        perror("Configure digital output");
        goto error;
    }

    printf("[OK] EIO13 configured as digital output\n");

    if (nv_dobot_digital_output_set(robot, OUTPUT_ADDRESS, 0) < 0) {
        perror("Initial LOW");
        goto error;
    }

    printf("[OK] EIO13 LOW acknowledged\n");

    sleep(1);

    if (nv_dobot_digital_output_set(robot, OUTPUT_ADDRESS, 1) < 0) {
        perror("HIGH");
        goto error;
    }

    printf("[OK] EIO13 HIGH acknowledged\n");

    printf("Measure output voltage now (10 seconds).\n");
    fflush(stdout);

    sleep(10);

    if (nv_dobot_digital_output_set(robot, OUTPUT_ADDRESS, 0) < 0) {
        perror("Final LOW");
        goto error;
    }

    printf("[OK] EIO13 LOW acknowledged\n");

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    printf("\nDigital output sequence completed.\n");

    return 0;

error:
    if (nv_dobot_digital_output_set(robot, OUTPUT_ADDRESS, 0) < 0) {
        fprintf(stderr, "WARNING: Output LOW not confirmed!\n");
    }

    nv_dobot_close(&robot);

    return 1;
}
