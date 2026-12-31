#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>

#include "netivex.h"

static int set_and_verify(nv_dobot_t *robot, uint8_t enabled, uint8_t sucking) {
    nv_suction_state_t actual;

    int result;

    if (enabled == 1 && sucking == 1) {
        result = nv_dobot_suction_on(robot);
    } else if (enabled == 1 && sucking == 0) {
        result = nv_dobot_suction_off(robot);
    } else if (enabled == 0 && sucking == 0) {
        result = nv_dobot_suction_disable(robot);
    } else {
        errno = EINVAL;
        return -1;
    }

    if (result < 0) return -1;
    if (nv_dobot_suction_get(robot, &actual) < 0) return -1;
    if (actual.enabled != enabled || actual.sucking != sucking) {
        errno = EPROTO;
        return -1;
    }

    return 0;
}

int main(int argc, char *argv[]) {
    int test_mode = 0;

    if (argc == 2 && strcmp(argv[1], "--test") == 0) {
        test_mode = 1;
    } else if (argc != 1) {
        fprintf(stderr, "Usage: %s [--test]\n", argv[0]);
        return 1;
    }

    nv_dobot_t *robot = NULL;
    nv_suction_state_t state;

    char input[32];

    printf("=== NETIVEX - SUCTION ===\n\n");

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("Open robot");
        return 1;
    }

    if (nv_dobot_suction_get(robot, &state) < 0) {
        perror("Get suction state");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("--- CURRENT STATE ---\n");

    printf("Enabled: %u\n", (unsigned int)state.enabled);
    printf("Sucking: %u\n", (unsigned int)state.sucking);

    if (!test_mode) {
        if (nv_dobot_close(&robot) < 0) {
            perror("Close robot");
            return 1;
        }
        return 0;
    }

    if (state.sucking != 0) {
        fprintf(stderr, "Suction is already active. Test cancelled.\n");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("\n--- SUCTION TEST ---\n");
    printf("Ensure the suction cup is unloaded.\n");
    printf("Type ANO to confirm: ");

    fflush(stdout);

    if (fgets(input, sizeof(input), stdin) == NULL || strcmp(input, "ANO\n") != 0) {
        printf("Test cancelled.\n");
        nv_dobot_close(&robot);
        return 0;
    }

    // ON
    if (set_and_verify(robot, 1, 1) < 0) {
        perror("Suction ON");
        goto error;
    }

    printf("[OK] Suction ON\n");

    sleep(1);

    // OFF
    if (set_and_verify(robot, 1, 0) < 0) {
        perror("Suction OFF");
        goto error;
    }

    printf("[OK] Suction OFF\n");

    // DISABLE
    if (set_and_verify(robot, 0, 0) < 0) {
        perror("Suction DISABLE");
        goto error;
    }

    printf("[OK] Suction DISABLE\n");

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    printf("\nSuction sequence completed.\n");

    return 0;

error:
    fprintf(stderr, "Suction test failed.\n");
    if (set_and_verify(robot, 0, 0) < 0) {
        fprintf(stderr, "WARNING: Suction shutdown not confirmed!\n");
    }

    nv_dobot_close(&robot);

    return 1;
}
