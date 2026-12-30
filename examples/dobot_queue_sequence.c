#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <inttypes.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <signal.h>

#include "netivex.h"

#define MOVE_DISTANCE 10.0f
#define MOVE_TIMEOUT 60.0
#define POSITION_TOLERANCE 0.5f
#define ANGLE_TOLERANCE 0.5f
#define CSV_FILE "build/dobot_queue_sequence.csv"

static volatile sig_atomic_t interrupted = 0;

static void on_signal(int sig) {
    (void)sig;
    interrupted = 1;
}

static double now(void) {
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) < 0) return -1.0;

    return ts.tv_sec + ts.tv_nsec / 1e9;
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

static int pose_matches(const nv_pose_t *a, const nv_pose_t *b) {
    float distance = hypotf(hypotf(a->x - b->x, a->y - b->y), a->z - b->z);

    return distance <= POSITION_TOLERANCE && fabsf(remainderf(a->r - b->r, 360.0f)) <= ANGLE_TOLERANCE;
}

static int log_sample(FILE *csv, double time, const nv_pose_t *pose, uint64_t index) {
    if (fprintf(csv,
                "%.6f,%.6f,%.6f,%.6f,%.6f,"
                "%.6f,%.6f,%.6f,%.6f,%" PRIu64 "\n",
                time, pose->x, pose->y, pose->z, pose->r, pose->j1, pose->j2, pose->j3, pose->j4, index) < 0) {

        return -1;
    }

    return fflush(csv);
}

static int monitor_sequence(nv_dobot_t *robot, uint64_t initial, uint64_t target, FILE *csv, double start_time) {
    uint64_t previous = initial;

    for (;;) {
        if (interrupted) {
            errno = ECANCELED;
            return -1;
        }

        double t = now();

        if (t < 0) return -1;
        if (t - start_time >= MOVE_TIMEOUT) {
            errno = ETIMEDOUT;
            return -1;
        }

        nv_pose_t pose;
        uint64_t index;

        if (check_alarms(robot) < 0 || nv_dobot_queue_get_index(robot, &index) < 0 ||
            nv_dobot_get_pose(robot, &pose) < 0) {
            return -1;
        }

        if (index < previous || index > target) {
            errno = EPROTO;
            return -1;
        }

        t = now();

        if (t < 0) return -1;

        if (interrupted) {
            errno = ECANCELED;
            return -1;
        }

        if (t - start_time >= MOVE_TIMEOUT) {
            errno = ETIMEDOUT;
            return -1;
        }

        if (log_sample(csv, t - start_time, &pose, index) < 0) {
            return -1;
        }

        printf("t=%6.3f X=%8.3f Y=%8.3f Z=%8.3f "
               "index=%" PRIu64 "/%" PRIu64 "\n",
               t - start_time, pose.x, pose.y, pose.z, index, target);

        if (index == target) return 0;

        previous = index;

        const struct timespec pause = {.tv_sec = 0, .tv_nsec = 100000000L};

        if (nanosleep(&pause, NULL) < 0 && errno != EINTR) {
            return -1;
        }
    }
}

int main(void) {
    nv_dobot_t *robot = NULL;

    nv_pose_t start;
    nv_pose_t actual;
    nv_pose_t planned;

    nv_ptp_common_params_t params;

    uint64_t initial;
    uint64_t indices[4];
    uint64_t before_start;

    const nv_ptp_delta_t delta[4] = {
        {.dx = -MOVE_DISTANCE}, {.dy = -MOVE_DISTANCE}, {.dx = MOVE_DISTANCE}, {.dy = MOVE_DISTANCE}};

    FILE *csv = NULL;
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

    printf("=== NETIVEX - QUEUE SEQUENCE TEST ===\n\n");

    step = "Check initial state";

    if (check_alarms(robot) < 0 || nv_dobot_get_pose(robot, &start) < 0 ||
        nv_dobot_ptp_get_common_params(robot, &params) < 0) {
        goto error;
    }

    if (fabsf(params.velocity_percent - 30.0f) > 0.001f || fabsf(params.acceleration_percent - 20.0f) > 0.001f) {
        errno = EINVAL;
        step = "Unexpected PTP parameters";
        goto error;
    }

    printf("START: X=%.3f Y=%.3f Z=%.3f R=%.3f\n", start.x, start.y, start.z, start.r);

    planned = start;

    for (size_t i = 0; i < 4; i++) {
        planned.x += delta[i].dx;
        planned.y += delta[i].dy;

        printf("POINT %zu: X=%.3f Y=%.3f Z=%.3f R=%.3f\n", i + 1, planned.x, planned.y, planned.z, planned.r);
    }

    printf("\nVelocity: %.2f %%\n", params.velocity_percent);

    printf("Acceleration: %.2f %%\n", params.acceleration_percent);

    printf("\nVerify reachability and entire movement path.\n");
    printf("Robot must be stationary and unloaded.\n");
    printf("Existing queue and CSV file will be cleared.\n");
    printf("Other control applications must be disconnected.\n");
    printf("Type ANO to confirm: ");

    fflush(stdout);

    if (fgets(input, sizeof(input), stdin) == NULL || strcmp(input, "ANO\n") != 0 || interrupted) {
        printf("Test cancelled.\n");
        result = 0;
        goto finish;
    }

    step = "Open CSV";

    csv = fopen(CSV_FILE, "w");

    if (csv == NULL) goto error;

    if (fputs("time,x,y,z,r,j1,j2,j3,j4,queue_index\n", csv) == EOF) {
        goto error;
    }

    // Prepare queue
    step = "Prepare queue";
    queue_touched = 1;

    if (nv_dobot_queue_stop(robot) < 0 || nv_dobot_queue_clear(robot) < 0) {
        goto error;
    }

    step = "Verify initial pose";

    if (nv_dobot_get_pose(robot, &actual) < 0 || check_alarms(robot) < 0 ||
        nv_dobot_queue_get_index(robot, &initial) < 0) {
        goto error;
    }

    if (!pose_matches(&actual, &start)) {
        errno = ECANCELED;
        goto error;
    }

    start = actual;

    if (log_sample(csv, 0.0, &start, initial) < 0) goto error;

    printf("\nInitial index: %" PRIu64 "\n", initial);

    // Enqueue all four commands
    uint64_t previous = initial;

    step = "Enqueue MOVL relative";

    for (size_t i = 0; i < 4; i++) {
        if (interrupted) {
            errno = ECANCELED;
            goto error;
        }

        if (nv_dobot_movl_relative_enqueue(robot, &delta[i], &indices[i]) < 0) {
            goto error;
        }

        if (previous == UINT64_MAX || indices[i] != previous + 1) {
            errno = EPROTO;
            goto error;
        }

        previous = indices[i];

        printf("[OK] Segment %zu queued: %" PRIu64 "\n", i + 1, indices[i]);
    }

    // Verify that nothing moved during enqueue
    step = "Verify stopped queue";

    if (nv_dobot_queue_get_index(robot, &before_start) < 0 || nv_dobot_get_pose(robot, &actual) < 0 ||
        check_alarms(robot) < 0) {
        goto error;
    }

    if (before_start != initial || !pose_matches(&actual, &start) || interrupted) {
        errno = ECANCELED;
        goto error;
    }

    printf("[OK] All commands queued without movement\n");

    // Start execution
    step = "Start queue";

    double start_time = now();

    if (start_time < 0) goto error;
    if (nv_dobot_queue_start(robot) < 0) goto error;

    printf("\n[OK] Queue started\n\n");

    step = "Monitor sequence";

    if (monitor_sequence(robot, initial, indices[3], csv, start_time) < 0) {
        goto error;
    }

    step = "Stop queue";

    if (nv_dobot_queue_stop(robot) < 0) goto error;

    // Final validation
    step = "Verify final state";

    if (nv_dobot_get_pose(robot, &actual) < 0 || check_alarms(robot) < 0) {
        goto error;
    }

    printf("\n--- FINAL POSE ---\n");

    printf("X = %.3f mm\n", actual.x);
    printf("Y = %.3f mm\n", actual.y);
    printf("Z = %.3f mm\n", actual.z);
    printf("R = %.3f deg\n", actual.r);

    printf("\n--- POSITION DIFFERENCES ---\n");

    printf("dX = %.6f mm\n", actual.x - start.x);
    printf("dY = %.6f mm\n", actual.y - start.y);
    printf("dZ = %.6f mm\n", actual.z - start.z);

    if (!pose_matches(&actual, &start)) {
        errno = ERANGE;
        goto error;
    }

    printf("[OK] Final queue index reached\n");
    printf("[OK] Return position verified\n");
    printf("[OK] No active alarms\n");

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
    }

    fprintf(stderr, "Test failed. Do not restart queue.\n");

finish:

    if (csv != NULL && fclose(csv) != 0) result = 1;
    if (nv_dobot_close(&robot) < 0) result = 1;
    if (result == 0 && queue_touched) {
        printf("\nQueue sequence completed.\n");
        printf("CSV: %s\n", CSV_FILE);
    }

    return result;
}
