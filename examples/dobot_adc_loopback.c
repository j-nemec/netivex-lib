#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "netivex.h"

#define OUTPUT_ADDRESS 14u
#define ADC_ADDRESS 15u
#define SAMPLE_COUNT 5u

int main(void) {
    nv_dobot_t *robot = NULL;

    const unsigned int levels[] = {0, 1, 0};

    char input[32];

    int result = 1;
    int output_attempted = 0;

    printf("=== NETIVEX - ADC LOOPBACK TEST ===\n\n");
    printf("Output: EIO%u\n", OUTPUT_ADDRESS);
    printf("Input:  EIO%u\n", ADC_ADDRESS);
    printf("Test sequence: LOW -> HIGH -> LOW\n");

    printf("\nVerify resistor divider wiring.\n");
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

    // Configure analog input first
    if (nv_dobot_io_set_mode(robot, ADC_ADDRESS, NV_IO_MODE_ADC) < 0) {
        perror("Configure ADC");
        goto cleanup;
    }

    printf("[OK] EIO15 configured as ADC\n");

    // Configure digital output
    output_attempted = 1;

    if (nv_dobot_io_set_mode(robot, OUTPUT_ADDRESS, NV_IO_MODE_DO) < 0) {
        perror("Configure digital output");
        goto cleanup;
    }

    printf("[OK] EIO14 configured as digital output\n");

    // Measurement sequence
    for (size_t phase = 0; phase < sizeof(levels) / sizeof(levels[0]); phase++) {
        printf("\n--- EIO14 %s ---\n", levels[phase] ? "HIGH" : "LOW");

        if (nv_dobot_digital_output_set(robot, OUTPUT_ADDRESS, levels[phase]) < 0) {
            perror("Set digital output");
            goto cleanup;
        }

        for (unsigned int i = 0; i < SAMPLE_COUNT; i++) {
            uint16_t value;

            sleep(1);

            if (nv_dobot_io_get_adc(robot, ADC_ADDRESS, &value) < 0) {
                perror("Read ADC");
                goto cleanup;
            }

            printf("Sample %02u: %4u\n", i + 1, (unsigned int)value);
            fflush(stdout);
        }
    }

    result = 0;

cleanup:

    // Always try to leave the output LOW
    if (output_attempted) {
        if (nv_dobot_digital_output_set(robot, OUTPUT_ADDRESS, 0) < 0) {
            fprintf(stderr, "WARNING: Output LOW not confirmed!\n");
            result = 1;
        }
    }

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        result = 1;
    }

    if (result == 0) {
        printf("\nADC loopback sequence completed.\n");
    }

    return result;
}
