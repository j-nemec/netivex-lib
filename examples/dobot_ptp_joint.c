#include <stdio.h>
#include "netivex.h"

int main(void) {
    nv_dobot_t *robot = NULL;
    nv_ptp_joint_params_t params;

    printf("=== NETIVEX - PTP JOINT PARAMETERS ===\n\n");

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("Open robot");
        return 1;
    }

    if (nv_dobot_ptp_get_joint_params(robot, &params) < 0) {
        perror("Get joint parameters");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("--- CURRENT PARAMETERS ---\n\n");
    printf("%-8s %12s %15s\n", "Joint", "Velocity", "Acceleration");
    printf("-------------------------------------\n");

    for (unsigned int i = 0; i < 4; i++) {
        printf("J%-7u %12.2f %15.2f\n", i + 1, params.velocity[i], params.acceleration[i]);
    }

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    return 0;
}
