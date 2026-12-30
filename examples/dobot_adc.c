#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "netivex.h"

#define ADC_ADDRESS 15u
#define SAMPLE_COUNT 10u

int main(void) {
    nv_dobot_t *robot = NULL;

    char input[32];
    int result = 0;

    printf("=== NETIVEX - ADC TEST ===\n\n");
    printf("Analog input: EIO%u\n", ADC_ADDRESS);
    printf("ADC resolution: 12 bits\n");
    printf("ADC range: 0 - 4095\n");

    printf("\nVerify that the input is safe to configure.\n");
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

    // Configure analog input
    if (nv_dobot_io_set_mode(robot, ADC_ADDRESS, NV_IO_MODE_ADC) < 0) {
        perror("Configure ADC");
        result = 1;
        goto cleanup;
    }

    printf("[OK] EIO15 configured as ADC\n\n");

    // Read ADC samples
    for (unsigned int i = 0; i < SAMPLE_COUNT; i++) {
        uint16_t value;

        if (nv_dobot_io_get_adc(robot, ADC_ADDRESS, &value) < 0) {
            perror("Read ADC");
            result = 1;
            goto cleanup;
        }

        printf("Sample %02u: %4u\n", i + 1, (unsigned int)value);
        fflush(stdout);
        sleep(1);
    }

    printf("\nADC sequence completed.\n");

cleanup:

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        result = 1;
    }

    return result;
}
