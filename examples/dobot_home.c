#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include <string.h>
#include <errno.h>

#include "netivex.h"

#define HOME_TIMEOUT_MS 60000

static int check_alarms(nv_dobot_t *robot) {
    nv_alarms_t alarms;

    if (nv_dobot_get_alarms(robot, &alarms) < 0) return -1;

    for (unsigned int i = 0; i < NV_ALARM_COUNT; i++) {
        if (nv_alarms_is_active(&alarms, i) == 1) {
            fprintf(stderr, "Active alarm: %u\n", i);
            errno = ECANCELED;
            return -1;
        }
    }

    return 0;
}

static void print_pose(const nv_pose_t *pose) {
    printf("X = %.3f mm\n", pose->x);
    printf("Y = %.3f mm\n", pose->y);
    printf("Z = %.3f mm\n", pose->z);
    printf("R = %.3f deg\n", pose->r);
}

int main(int argc, char *argv[]) {
    if (argc != 2 || strcmp(argv[1], "--confirm-home") != 0) {
        fprintf(stderr, "Usage: %s --confirm-home\n", argv[0]);

        return 1;
    }

    nv_dobot_t *robot = NULL;

    nv_pose_t pose;

    uint64_t initial_index;
    uint64_t home_index;

    int stop_needed = 0;

    const char *step = "Open robot";

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror(step);
        return 1;
    }

    printf("=== NETIVEX - HOME ===\n\n");

    step = "Check initial alarms";

    if (check_alarms(robot) < 0) goto error;

    printf("[OK] No active alarms\n");

    step = "Get initial pose";

    if (nv_dobot_get_pose(robot, &pose) < 0) goto error;

    printf("\n--- INITIAL POSE ---\n");
    print_pose(&pose);

    step = "Stop queue";

    if (nv_dobot_queue_stop(robot) < 0) goto error;

    printf("\n[OK] Queue stop acknowledged\n");

    step = "Clear queue";

    if (nv_dobot_queue_clear(robot) < 0) goto error;

    printf("[OK] Queue clear acknowledged\n");

    step = "Get initial index";

    if (nv_dobot_queue_get_index(robot, &initial_index) < 0) goto error;

    printf("Initial index: %" PRIu64 "\n", initial_index);

    step = "Enqueue HOME";

    if (nv_dobot_home_enqueue(robot, &home_index) < 0) goto error;

    printf("HOME index: %" PRIu64 "\n", home_index);

    if (home_index <= initial_index) {
        step = "Unexpected HOME index";
        errno = EPROTO;

        goto error;
    }

    step = "Check alarms before START";

    if (check_alarms(robot) < 0) goto error;

    step = "Start queue";

    stop_needed = 1;

    if (nv_dobot_queue_start(robot) < 0) goto error;

    printf("[OK] Queue start acknowledged\n");
    printf("Waiting for HOME index...\n");

    step = "Wait for HOME";

    if (nv_dobot_queue_wait(robot, home_index, HOME_TIMEOUT_MS) < 0) {
        goto error;
    }

    printf("[OK] HOME index reached\n");
    step = "Stop queue after HOME";

    stop_needed = 0;

    if (nv_dobot_queue_stop(robot) < 0) goto error;

    step = "Get final pose";

    if (nv_dobot_get_pose(robot, &pose) < 0) goto error;

    printf("\n--- FINAL POSE ---\n");
    print_pose(&pose);

    step = "Check final alarms";

    if (check_alarms(robot) < 0) goto error;

    printf("\n[OK] No active alarms\n");

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    printf("\nHOME sequence completed.\n");

    return 0;

error:

    perror(step);

    if (stop_needed) {
        if (nv_dobot_queue_stop(robot) < 0) {
            fprintf(stderr, "WARNING: Queue stop not confirmed!\n");
        }
    }

    fprintf(stderr, "HOME failed. Do not restart queue automatically.\n");

    nv_dobot_close(&robot);

    return 1;
}
