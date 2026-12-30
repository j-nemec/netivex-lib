#include <stdio.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <inttypes.h>

#include "netivex.h"

#define MOVE_DISTANCE 10.0f
#define POSITION_TOLERANCE 0.5f
#define ANGLE_TOLERANCE 0.5f
#define JUMP_TEST_MARGIN 5.0f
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

static int jump_clearance_ok(float start_z, float target_z, const nv_ptp_jump_params_t *params) {
    float estimated_top = fmaxf(start_z, target_z) + params->jump_height_mm;

    return params->jump_height_mm > 0.0f && estimated_top + JUMP_TEST_MARGIN <= params->z_limit_mm;
}

int main(void) {
    nv_dobot_t *robot = NULL;
    nv_pose_t start;
    nv_pose_t actual;

    nv_ptp_common_params_t params;
    nv_ptp_jump_params_t jump_params;
    nv_ptp_jump_params_t verified_jump_params;

    uint64_t initial_index;
    uint64_t target_index;

    char input[32];

    int stop_needed = 0;

    const char *step = "Open robot";

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror(step);
        return 1;
    }

    printf("=== NETIVEX - JUMP TEST ===\n\n");

    step = "Check initial alarms";

    if (check_alarms(robot) < 0) goto error;
    step = "Get initial pose";

    if (nv_dobot_get_pose(robot, &start) < 0) goto error;

    step = "Read JUMP parameters";

    if (nv_dobot_ptp_get_jump_params(robot, &jump_params) < 0) goto error;

    // ========================================
    // CALCULATE TARGET POSITION
    // ========================================

    nv_ptp_target_t initial = {.x = start.x, .y = start.y, .z = start.z, .r = start.r};

    nv_ptp_target_t target = initial;

    target.x += MOVE_DISTANCE;

    // ========================================
    // PRINT PARAMETERS
    // ========================================

    printf("--- INITIAL POSE ---\n");
    print_pose(&start);

    printf("\n--- TARGET POSE ---\n");

    printf("X = %.3f mm\n", target.x);
    printf("Y = %.3f mm\n", target.y);
    printf("Z = %.3f mm\n", target.z);
    printf("R = %.3f deg\n", target.r);

    printf("\n--- JUMP PARAMETERS ---\n");

    printf("Jump height: %.2f mm\n", jump_params.jump_height_mm);
    printf("Z limit:     %.2f mm\n", jump_params.z_limit_mm);
    printf("Estimated top: %.2f mm\n", fmaxf(start.z, target.z) + jump_params.jump_height_mm);

    if (!jump_clearance_ok(start.z, target.z, &jump_params)) {
        errno = ERANGE;
        step = "Insufficient JUMP height clearance";
        goto error;
    }

    // ========================================
    // USER CONFIRMATION
    // ========================================

    printf("\nVerify target reachability and clear workspace.\n");
    printf("JUMP includes lifting and lowering motion.\n");
    printf("Verify the entire movement path.\n");
    printf("Existing command queue will be cleared.\n");
    printf("Type ANO to confirm: ");

    fflush(stdout);

    if (fgets(input, sizeof(input), stdin) == NULL || strcmp(input, "ANO\n") != 0) {
        printf("Movement cancelled.\n");
        nv_dobot_close(&robot);
        return 0;
    }

    // ========================================
    // PREPARE QUEUE
    // ========================================

    step = "Stop queue";

    if (nv_dobot_queue_stop(robot) < 0) goto error;

    step = "Clear queue";

    if (nv_dobot_queue_clear(robot) < 0) goto error;

    // ========================================
    // VERIFY PTP PARAMETERS
    // ========================================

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

    step = "Verify JUMP parameters";

    if (nv_dobot_ptp_get_jump_params(robot, &verified_jump_params) < 0) goto error;

    if (fabsf(verified_jump_params.jump_height_mm - jump_params.jump_height_mm) > 0.001f ||
        fabsf(verified_jump_params.z_limit_mm - jump_params.z_limit_mm) > 0.001f) {
        errno = ECANCELED;
        step = "JUMP parameters changed";
        goto error;
    }

    if (!jump_clearance_ok(actual.z, target.z, &verified_jump_params)) {
        errno = ERANGE;
        step = "Insufficient JUMP height clearance";
        goto error;
    }

    step = "Check alarms before movement";

    if (check_alarms(robot) < 0) goto error;

    // ========================================
    // ENQUEUE JUMP
    // ========================================

    step = "Get initial queue index";

    if (nv_dobot_queue_get_index(robot, &initial_index) < 0) goto error;

    step = "Enqueue JUMP";

    if (nv_dobot_jump_enqueue(robot, &target, &target_index) < 0) goto error;

    printf("\nInitial index: %" PRIu64 "\n", initial_index);
    printf("JUMP index:    %" PRIu64 "\n", target_index);

    if (target_index <= initial_index) {
        errno = EPROTO;
        step = "Unexpected JUMP index";
        goto error;
    }

    // ========================================
    // EXECUTE MOVEMENT
    // ========================================

    step = "Start queue";
    stop_needed = 1;

    if (nv_dobot_queue_start(robot) < 0) goto error;

    printf("Waiting for movement...\n");

    step = "Wait for JUMP";

    if (nv_dobot_queue_wait(robot, target_index, MOVE_TIMEOUT_MS) < 0) goto error;

    printf("[OK] JUMP index reached\n");

    step = "Stop queue after movement";

    if (nv_dobot_queue_stop(robot) < 0) goto error;

    stop_needed = 0;

    // ========================================
    // VERIFY FINAL POSITION
    // ========================================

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

    printf("\nJUMP sequence completed.\n");

    return 0;

    // ========================================
    // ERROR HANDLING
    // ========================================

error:

    perror(step);

    if (stop_needed) {
        if (nv_dobot_queue_stop(robot) < 0) {
            fprintf(stderr, "WARNING: Queue stop not confirmed!\n");
        }
    }

    fprintf(stderr, "Test failed. Do not restart queue.\n");

    nv_dobot_close(&robot);

    return 1;
}
