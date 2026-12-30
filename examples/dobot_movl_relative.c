#include <stdio.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <inttypes.h>

#include "netivex.h"

#define MOVE_DISTANCE 10.0f
#define POSITION_TOLERANCE 0.5f
#define ANGLE_TOLERANCE 0.5f
#define MOVE_TIMEOUT_MS 60000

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

static int pose_matches(const nv_pose_t *actual, const nv_ptp_target_t *target) {
    return fabsf(actual->x - target->x) <= POSITION_TOLERANCE && fabsf(actual->y - target->y) <= POSITION_TOLERANCE &&
           fabsf(actual->z - target->z) <= POSITION_TOLERANCE && fabsf(actual->r - target->r) <= ANGLE_TOLERANCE;
}

int main(void) {
    nv_dobot_t *robot = NULL;

    nv_pose_t start;
    nv_pose_t actual;

    nv_ptp_common_params_t params;

    uint64_t initial_index;
    uint64_t target_index;

    char input[32];

    int stop_needed = 0;

    const char *step = "Open robot";

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror(step);
        return 1;
    }

    printf("=== NETIVEX - MOVL RELATIVE TEST ===\n\n");

    step = "Check initial alarms";

    if (check_alarms(robot) < 0) goto error;

    step = "Get initial pose";

    if (nv_dobot_get_pose(robot, &start) < 0) goto error;

    nv_ptp_target_t initial = {.x = start.x, .y = start.y, .z = start.z, .r = start.r};

    const nv_ptp_delta_t delta = {.dx = -MOVE_DISTANCE, .dy = 0.0f, .dz = 0.0f, .dr = 0.0f};

    nv_ptp_target_t target = {
        .x = initial.x + delta.dx, .y = initial.y + delta.dy, .z = initial.z + delta.dz, .r = initial.r + delta.dr};

    printf("--- INITIAL POSE ---\n");
    print_pose(&start);

    printf("\n--- TARGET POSE ---\n");
    printf("X = %.3f mm\n", target.x);
    printf("Y = %.3f mm\n", target.y);
    printf("Z = %.3f mm\n", target.z);
    printf("R = %.3f deg\n", target.r);

    printf("\nVerify target reachability and clear workspace.\n");
    printf("MOVL requests linear Cartesian motion.\n");
    printf("Existing command queue will be cleared.\n");
    printf("Type ANO to confirm: ");

    fflush(stdout);

    if (fgets(input, sizeof(input), stdin) == NULL || strcmp(input, "ANO\n") != 0) {
        printf("Movement cancelled.\n");
        nv_dobot_close(&robot);
        return 0;
    }

    step = "Stop queue";

    if (nv_dobot_queue_stop(robot) < 0) goto error;

    step = "Clear queue";

    if (nv_dobot_queue_clear(robot) < 0) goto error;

    step = "Read PTP parameters";

    if (nv_dobot_ptp_get_common_params(robot, &params) < 0) goto error;

    if (fabsf(params.velocity_percent - 30.0f) > 0.001f || fabsf(params.acceleration_percent - 20.0f) > 0.001f) {
        errno = EINVAL;
        step = "Unexpected PTP parameters";

        goto error;
    }

    step = "Verify initial pose";

    if (nv_dobot_get_pose(robot, &actual) < 0) goto error;

    if (!pose_matches(&actual, &initial)) {
        errno = ECANCELED;
        step = "Initial pose changed";

        goto error;
    }

    step = "Check alarms before movement";

    if (check_alarms(robot) < 0) goto error;

    step = "Get initial queue index";

    if (nv_dobot_queue_get_index(robot, &initial_index) < 0) {
        goto error;
    }

    step = "Enqueue MOVL";

    if (nv_dobot_movl_relative_enqueue(robot, &delta, &target_index) < 0) {
        goto error;
    }

    printf("\nInitial index: %" PRIu64 "\n", initial_index);
    printf("MOVL index:    %" PRIu64 "\n", target_index);

    if (target_index <= initial_index) {
        errno = EPROTO;
        step = "Unexpected MOVL index";

        goto error;
    }

    step = "Start queue";

    stop_needed = 1;

    if (nv_dobot_queue_start(robot) < 0) goto error;

    printf("Waiting for movement...\n");

    step = "Wait for MOVL";

    if (nv_dobot_queue_wait(robot, target_index, MOVE_TIMEOUT_MS) < 0) {
        goto error;
    }

    printf("[OK] MOVL index reached\n");

    step = "Stop queue after movement";

    if (nv_dobot_queue_stop(robot) < 0) goto error;

    stop_needed = 0;

    step = "Get final pose";

    if (nv_dobot_get_pose(robot, &actual) < 0) goto error;

    printf("\n--- FINAL POSE ---\n");
    print_pose(&actual);

    printf("\n--- POSITION DIFFERENCES ---\n");
    printf("dX = %.3f mm\n", actual.x - target.x);
    printf("dY = %.3f mm\n", actual.y - target.y);
    printf("dZ = %.3f mm\n", actual.z - target.z);
    printf("dR = %.3f deg\n", actual.r - target.r);

    if (!pose_matches(&actual, &target)) {
        errno = ERANGE;
        step = "Target position tolerance exceeded";

        goto error;
    }

    step = "Check final alarms";

    if (check_alarms(robot) < 0) goto error;

    printf("\n[OK] Target position verified\n");
    printf("[OK] No active alarms\n");

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    printf("\nMOVL sequence completed.\n");

    return 0;

error:

    perror(step);

    if (stop_needed) {
        if (nv_dobot_queue_stop(robot) < 0) {
            fprintf(stderr, "WARNING: Queue stop not confirmed!\n");
        }
    }

    fprintf(stderr, "Movement failed. Do not restart queue.\n");

    nv_dobot_close(&robot);

    return 1;
}
