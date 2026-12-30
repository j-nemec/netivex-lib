#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <inttypes.h>
#include <time.h>
#include <signal.h>

#include "netivex.h"

#define SAFE_Z 70.0f
#define CHECK_LIFT 10.0f
#define MOVE_TIMEOUT_MS 60000
#define POSITION_TOLERANCE 0.5f
#define ANGLE_TOLERANCE 0.5f

static const nv_ptp_target_t pick = {.x = 53.803f, .y = 248.234f, .z = -33.369f, .r = 77.771f};

static const nv_ptp_target_t place = {.x = 253.572f, .y = 131.274f, .z = -32.654f, .r = 27.371f};

static volatile sig_atomic_t interrupted = 0;

static void on_signal(int sig) {
    (void)sig;
    interrupted = 1;
}

static int check_robot(nv_dobot_t *robot) {
    if (interrupted) {
        errno = ECANCELED;
        return -1;
    }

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
    float distance = hypotf(hypotf(pose->x - target->x, pose->y - target->y), pose->z - target->z);

    return distance <= POSITION_TOLERANCE && fabsf(remainderf(pose->r - target->r, 360.0f)) <= ANGLE_TOLERANCE;
}

static int valid_start(const nv_pose_t *pose, const nv_ptp_target_t *point) {
    return hypotf(pose->x - point->x, pose->y - point->y) <= POSITION_TOLERANCE &&
           fabsf(remainderf(pose->r - point->r, 360.0f)) <= ANGLE_TOLERANCE &&
           pose->z >= point->z - POSITION_TOLERANCE && pose->z <= SAFE_Z + POSITION_TOLERANCE;
}

static int move_checked(nv_dobot_t *robot, const nv_ptp_target_t *from, const nv_ptp_target_t *target) {
    nv_pose_t actual;
    uint64_t initial;
    uint64_t queued;
    uint64_t before_start;

    if (check_robot(robot) < 0 || nv_dobot_get_pose(robot, &actual) < 0 ||
        nv_dobot_queue_get_index(robot, &initial) < 0) {
        return -1;
    }

    if (!pose_matches(&actual, from)) {
        errno = ECANCELED;
        return -1;
    }

    if (pose_matches(&actual, target)) return 0;
    if (nv_dobot_movl_enqueue(robot, target, &queued) < 0) return -1;

    if (initial == UINT64_MAX || queued != initial + 1) {
        errno = EPROTO;
        return -1;
    }

    if (nv_dobot_queue_get_index(robot, &before_start) < 0) return -1;

    if (before_start != initial || interrupted) {
        errno = ECANCELED;
        return -1;
    }

    if (nv_dobot_queue_start(robot) < 0) return -1;

    if (nv_dobot_queue_wait(robot, queued, MOVE_TIMEOUT_MS) < 0) {
        return -1;
    }

    if (interrupted) {
        errno = ECANCELED;
        return -1;
    }

    if (nv_dobot_queue_stop(robot) < 0 || nv_dobot_get_pose(robot, &actual) < 0 || check_robot(robot) < 0) {
        return -1;
    }

    if (!pose_matches(&actual, target)) {
        errno = ERANGE;
        return -1;
    }

    printf("[OK] Position verified, index=%" PRIu64 "\n", queued);
    return 0;
}

static int suction_checked(nv_dobot_t *robot, uint8_t enabled, uint8_t sucking) {
    const nv_suction_state_t requested = {.enabled = enabled, .sucking = sucking};

    nv_suction_state_t actual;

    if (check_robot(robot) < 0 || nv_dobot_suction_set(robot, &requested) < 0 ||
        nv_dobot_suction_get(robot, &actual) < 0) {
        return -1;
    }

    if (actual.enabled != enabled || actual.sucking != sucking) {
        errno = EPROTO;
        return -1;
    }

    printf("[OK] Suction: enabled=%u, sucking=%u\n", (unsigned int)actual.enabled, (unsigned int)actual.sucking);

    const struct timespec pause = {.tv_sec = 1, .tv_nsec = 0};

    if (nanosleep(&pause, NULL) < 0) return -1;

    return check_robot(robot);
}

int main(int argc, char **argv) {
    int execute;

    if (argc != 2) {
        printf("Usage: %s --dry-run | --execute\n", argv[0]);
        return 1;
    }

    if (strcmp(argv[1], "--dry-run") == 0) {
        execute = 0;
    } else if (strcmp(argv[1], "--execute") == 0) {
        execute = 1;
    } else {
        fprintf(stderr, "Invalid argument.\n");
        return 1;
    }

    nv_dobot_t *robot = NULL;

    nv_pose_t actual;
    nv_suction_state_t suction;

    nv_ptp_common_params_t original_params;
    nv_ptp_common_params_t verified_params;

    const nv_ptp_common_params_t test_params = {.velocity_percent = 80.0f, .acceleration_percent = 80.0f};

    char input[32];

    int result = 1;
    int queue_touched = 0;

    const char *step = "Signal configuration";

    struct sigaction sa = {0};

    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);

    if (sigaction(SIGINT, &sa, NULL) < 0 || sigaction(SIGTERM, &sa, NULL) < 0) {
        perror(step);
        return 1;
    }

    step = "Open robot";

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror(step);
        return 1;
    }

    printf("=== NETIVEX - PICK AND PLACE ===\n\n");
    printf("Mode: %s\n", execute ? "EXECUTE" : "DRY RUN");

    step = "Check initial state";

    if (check_robot(robot) < 0 || nv_dobot_get_pose(robot, &actual) < 0 || nv_dobot_suction_get(robot, &suction) < 0 ||
        nv_dobot_ptp_get_common_params(robot, &original_params) < 0) {

        goto error;
    }

    if (suction.sucking || (!valid_start(&actual, &pick) && !valid_start(&actual, &place))) {
        errno = EINVAL;
        step = "Unexpected initial pose or suction state";
        goto error;
    }

    nv_ptp_target_t current = {.x = actual.x, .y = actual.y, .z = actual.z, .r = actual.r};

    nv_ptp_target_t start_above = current;
    nv_ptp_target_t pick_above = pick;
    nv_ptp_target_t place_above = place;
    nv_ptp_target_t pick_check = pick;

    start_above.z = SAFE_Z;
    pick_above.z = SAFE_Z;
    place_above.z = SAFE_Z;
    pick_check.z += CHECK_LIFT;

    const nv_ptp_target_t points[] = {start_above, pick_above,  pick,  pick_check,
                                      pick_above,  place_above, place, place_above};

    const char *names[] = {"Initial vertical lift", "Move above PICK",  "Descend to PICK",  "Check lift",
                           "Lift to safe height",   "Move above PLACE", "Descend to PLACE", "Final vertical lift"};

    for (size_t i = 0; i < sizeof(points) / sizeof(points[0]); i++) {
        printf("%zu. %s: X=%.3f Y=%.3f Z=%.3f R=%.3f\n", i + 1, names[i], points[i].x, points[i].y, points[i].z,
               points[i].r);
    }

    printf("\nVerify ALL movement points and paths.\n");
    printf("Existing command queue will be cleared.\n");
    printf("Keep the workspace clear.\n");
    printf("Test speed: 10 %% / acceleration: 10 %%\n");

    if (execute) {
        printf("Complete a successful dry run first.\n");
    } else {
        printf("Remove the object for the dry run.\n");
    }

    printf("Type ANO to confirm: ");
    fflush(stdout);

    if (fgets(input, sizeof(input), stdin) == NULL || strcmp(input, "ANO\n") != 0 || interrupted) {
        printf("Test cancelled.\n");
        result = 0;
        goto finish;
    }

    step = "Prepare queue";
    queue_touched = 1;

    if (nv_dobot_queue_stop(robot) < 0 || nv_dobot_queue_clear(robot) < 0) {
        goto error;
    }

    step = "Set and verify test speed";

    if (nv_dobot_ptp_set_common_params(robot, &test_params) < 0 ||
        nv_dobot_ptp_get_common_params(robot, &verified_params) < 0) {
        goto error;
    }

    if (fabsf(verified_params.velocity_percent - 80.0f) > 0.001f ||
        fabsf(verified_params.acceleration_percent - 80.0f) > 0.001f) {
        errno = EPROTO;
        goto error;
    }

    if (execute) {
        step = "Initialize suction";
        if (suction_checked(robot, 1, 0) < 0) goto error;
    }

    for (size_t i = 0; i < sizeof(points) / sizeof(points[0]); i++) {
        step = names[i];

        printf("\n--- %s ---\n", step);

        if (move_checked(robot, &current, &points[i]) < 0) goto error;

        current = points[i];

        if (execute && i == 2) {
            step = "Suction ON";

            if (suction_checked(robot, 1, 1) < 0) goto error;
        }

        if (execute && i == 3) {
            step = "Verify grip";

            printf("Verify that the object is held.\n");
            printf("Type ANO to continue: ");
            fflush(stdout);

            if (fgets(input, sizeof(input), stdin) == NULL || strcmp(input, "ANO\n") != 0 || interrupted) {
                errno = ECANCELED;
                goto error;
            }
        }

        if (execute && i == 6) {
            step = "Suction OFF";
            if (suction_checked(robot, 1, 0) < 0) goto error;
        }
    }

    if (execute) {
        step = "Disable suction";

        if (suction_checked(robot, 0, 0) < 0) goto error;
    }

    step = "Restore original PTP parameters";

    if (nv_dobot_ptp_set_common_params(robot, &original_params) < 0) {
        goto error;
    }

    result = 0;
    goto finish;

error:

    perror(step);

    if (queue_touched) {
        if (nv_dobot_queue_force_stop(robot) < 0) {
            fprintf(stderr, "WARNING: FORCE STOP not confirmed!\n"
                            "Use physical stopping procedure.\n");
        } else if (nv_dobot_queue_clear(robot) < 0) {
            fprintf(stderr, "WARNING: Queue clear not confirmed!\n");
        }

        fprintf(stderr, "Suction and speed settings may remain unchanged.\n"
                        "Check the robot manually. Do not restart queue.\n");
    }

finish:

    if (nv_dobot_close(&robot) < 0) result = 1;
    if (result == 0 && queue_touched) {
        printf("\n%s completed.\n", execute ? "Pick and place" : "Dry run");
    }

    return result;
}
