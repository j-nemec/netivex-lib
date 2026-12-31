#include "netivex.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <errno.h>

#define MOVE_TIMEOUT_MS 60000
#define POSITION_TOLERANCE 0.5f
#define ANGLE_TOLERANCE 0.5f

static void print_pose(const nv_pose_t *pose) {
    printf("X = %.3f mm\n", pose->x);
    printf("Y = %.3f mm\n", pose->y);
    printf("Z = %.3f mm\n", pose->z);
    printf("R = %.3f deg\n", pose->r);

    printf("J1 = %.3f deg\n", pose->j1);
    printf("J2 = %.3f deg\n", pose->j2);
    printf("J3 = %.3f deg\n", pose->j3);
    printf("J4 = %.3f deg\n", pose->j4);
}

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

static int pose_matches(const nv_pose_t *pose, const nv_ptp_target_t *target) {
    return fabsf(pose->x - target->x) <= POSITION_TOLERANCE && fabsf(pose->y - target->y) <= POSITION_TOLERANCE &&
           fabsf(pose->z - target->z) <= POSITION_TOLERANCE && fabsf(pose->r - target->r) <= ANGLE_TOLERANCE;
}

int main(int argc, char **argv) {
    if (argc < 2 || argc > 4) {
        fprintf(stderr,
                "Usage:\n"
                "  %s DEVICE pose\n"
                "  %s DEVICE home\n"
                "  %s DEVICE movl|movj|jump|relative +10|-10\n",
                argv[0], argv[0], argv[0]);

        return 1;
    }

    const char *device = argv[1];
    const char *mode = argc >= 3 ? argv[2] : "pose";

    int is_pose = strcmp(mode, "pose") == 0;
    int is_home = strcmp(mode, "home") == 0;

    int is_ptp = strcmp(mode, "movj") == 0 || strcmp(mode, "movl") == 0 || strcmp(mode, "jump") == 0 ||
                 strcmp(mode, "relative") == 0;

    if (!is_pose && !is_home && !is_ptp) {
        fprintf(stderr, "Unknown motion mode.\n");
        return 1;
    }

    if ((is_ptp && argc != 4) || (!is_ptp && argc > 3)) {
        fprintf(stderr, "Invalid arguments.\n");
        return 1;
    }

    float dz = 0.0f;

    if (is_ptp) {
        if (strcmp(argv[3], "+10") == 0) {
            dz = 10.0f;
        } else if (strcmp(argv[3], "-10") == 0) {
            dz = -10.0f;
        } else {
            fprintf(stderr, "Use +10 or -10.\n");
            return 1;
        }
    }

    nv_dobot_t *robot = NULL;

    nv_pose_t initial;
    nv_pose_t actual;

    const char *step = "Open robot";

    if (nv_dobot_open(&robot, device) < 0) {
        perror(step);
        return 1;
    }

    puts("=== NETIVEX HIGH-LEVEL API TEST ===");

    step = "Get initial pose";

    if (nv_dobot_get_pose(robot, &initial) < 0) goto error;

    puts("\n--- INITIAL POSE ---");
    print_pose(&initial);

    step = "Check initial alarms";

    if (check_alarms(robot) < 0) goto error;

    puts("[OK] No active alarms");

    if (is_pose) goto success;

    nv_ptp_target_t start = {.x = initial.x, .y = initial.y, .z = initial.z, .r = initial.r};

    nv_ptp_target_t target = start;

    target.z += dz;

    if (is_ptp) {
        nv_ptp_common_params_t params;

        step = "Read PTP parameters";

        if (nv_dobot_ptp_get_common_params(robot, &params) < 0) goto error;

        printf("\nVelocity: %.2f %%\n", params.velocity_percent);

        printf("Acceleration: %.2f %%\n", params.acceleration_percent);

        if (params.velocity_percent <= 0.0f || params.velocity_percent > 30.0f || params.acceleration_percent <= 0.0f ||
            params.acceleration_percent > 20.0f) {

            fprintf(stderr, "Unexpected PTP parameters.\n");

            errno = EINVAL;
            step = "Verify PTP parameters";
            goto error;
        }

        printf("\n--- TARGET POSE ---\n");
        printf("X = %.3f mm\n", target.x);
        printf("Y = %.3f mm\n", target.y);
        printf("Z = %.3f mm\n", target.z);
        printf("R = %.3f deg\n", target.r);
    }

    if (strcmp(mode, "jump") == 0) {
        nv_ptp_jump_params_t params;

        step = "Read jump parameters";

        if (nv_dobot_ptp_get_jump_params(robot, &params) < 0) goto error;

        printf("\nJump height: %.3f mm\n", params.jump_height_mm);

        printf("Z limit: %.3f mm\n", params.z_limit_mm);
    }

    printf("\nRequested operation: %s\n", mode);

    puts("Verify the robot is stationary.");
    puts("Verify target reachability and clear workspace.");
    puts("Existing queue will be cleared.");

    printf("Type ANO to confirm: ");
    fflush(stdout);

    char input[32];

    if (fgets(input, sizeof(input), stdin) == NULL || strcmp(input, "ANO\n") != 0) {

        puts("Operation cancelled.");
        goto success;
    }

    step = "Prepare high-level motion";

    if (nv_dobot_motion_prepare(robot, 5000) < 0) goto error;

    step = "Verify initial pose";

    if (nv_dobot_get_pose(robot, &actual) < 0) goto error;

    if (!pose_matches(&actual, &start)) {
        errno = ECANCELED;
        goto error;
    }

    step = "Execute high-level motion";

    int result;

    if (is_home) {
        result = nv_dobot_home(robot, MOVE_TIMEOUT_MS);

    } else if (strcmp(mode, "movj") == 0) {
        result = nv_dobot_movj(robot, &target, MOVE_TIMEOUT_MS);

    } else if (strcmp(mode, "movl") == 0) {
        result = nv_dobot_movl(robot, &target, MOVE_TIMEOUT_MS);

    } else if (strcmp(mode, "jump") == 0) {
        result = nv_dobot_jump(robot, &target, MOVE_TIMEOUT_MS);

    } else {
        const nv_ptp_delta_t delta = {.dx = 0.0f, .dy = 0.0f, .dz = dz, .dr = 0.0f};

        result = nv_dobot_movl_relative(robot, &delta, MOVE_TIMEOUT_MS);
    }

    if (result < 0) goto error;

    puts("[OK] High-level motion completed");

    step = "Get final pose";

    if (nv_dobot_get_pose(robot, &actual) < 0) goto error;

    puts("\n--- FINAL POSE ---");
    print_pose(&actual);

    if (is_ptp) {
        printf("\ndX = %.3f mm\n", actual.x - target.x);
        printf("dY = %.3f mm\n", actual.y - target.y);
        printf("dZ = %.3f mm\n", actual.z - target.z);
        printf("dR = %.3f deg\n", actual.r - target.r);

        step = "Verify target position";

        if (!pose_matches(&actual, &target)) {
            errno = ERANGE;
            goto error;
        }

        puts("[OK] Target position verified");
    }

    step = "Check final alarms";

    if (check_alarms(robot) < 0) goto error;

    puts("[OK] No active alarms");

success:

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    return 0;

error:

    perror(step);

    fprintf(stderr, "Operation failed. Do not restart the queue.\n");

    nv_dobot_close(&robot);

    return 1;
}
