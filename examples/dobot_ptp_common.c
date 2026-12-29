#include <stdio.h>
#include <string.h>
#include <math.h>

#include "netivex.h"

static void print_params(const nv_ptp_common_params_t *params) {
    printf("Velocity:     %.2f %%\n", params->velocity_percent);
    printf("Acceleration: %.2f %%\n", params->acceleration_percent);
}

int main(int argc, char *argv[]) {
    int set_reference = 0;

    if (argc == 2 && strcmp(argv[1], "--set-reference") == 0) {
        set_reference = 1;
    } else if (argc != 1) {
        fprintf(stderr, "Usage: %s [--set-reference]\n", argv[0]);

        return 1;
    }

    nv_dobot_t *robot = NULL;
    nv_ptp_common_params_t params;

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("nv_dobot_open");
        return 1;
    }

    printf("=== NETIVEX - PTP COMMON PARAMETERS ===\n\n");

    if (nv_dobot_ptp_get_common_params(robot, &params) < 0) {
        perror("Get common parameters");
        goto error;
    }

    printf("--- CURRENT PARAMETERS ---\n");
    print_params(&params);

    if (set_reference) {
        const nv_ptp_common_params_t target = {
            .velocity_percent = 30.0f,
            .acceleration_percent = 20.0f
        };

        if (nv_dobot_ptp_set_common_params(robot, &target) < 0) {
            perror("Set common parameters");
            goto error;
        }

        printf("\n[OK] Set command acknowledged\n");

        if (nv_dobot_ptp_get_common_params(robot, &params) < 0) {
            perror("Verify common parameters");
            goto error;
        }

        printf("\n--- VERIFIED PARAMETERS ---\n");

        print_params(&params);

        if (fabsf(params.velocity_percent - target.velocity_percent) > 0.001f ||
            fabsf(params.acceleration_percent - target.acceleration_percent) > 0.001f) {

            fprintf(stderr, "Parameter mismatch!\n");
            goto error;
        }

        printf("\n[OK] Parameters verified\n");
    }

    if (nv_dobot_close(&robot) < 0) {
        perror("nv_dobot_close");
        return 1;
    }

    return 0;

error:

    nv_dobot_close(&robot);
    return 1;
}
