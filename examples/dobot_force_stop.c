#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "netivex.h"

int main(void) {
    nv_dobot_t *robot = NULL;

    uint64_t index_before;
    uint64_t index_after;

    char input[32];

    int result = 1;

    printf("=== NETIVEX - FORCE STOP TEST ===\n\n");
    printf("Ensure the robot is stationary and unloaded.\n");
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

    if (nv_dobot_queue_get_index(robot, &index_before) < 0) {
        perror("Get initial queue index");
        goto cleanup;
    }

    printf("Initial index: %" PRIu64 "\n", index_before);

    if (nv_dobot_queue_force_stop(robot) < 0) {
        perror("Queue FORCE STOP");
        goto cleanup;
    }

    printf("[OK] Queue FORCE STOP acknowledged\n");

    if (nv_dobot_queue_get_index(robot, &index_after) < 0) {
        perror("Get final queue index");
        goto cleanup;
    }

    printf("Final index:   %" PRIu64 "\n", index_after);

    result = 0;

cleanup:
    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        result = 1;
    }

    if (result == 0) {
        printf("\nForce stop command test completed.\n");
    }

    return result;
}
