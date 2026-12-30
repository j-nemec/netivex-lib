#include <stdio.h>
#include "netivex.h"

int main(void) {

    nv_dobot_t *robot = NULL;
    nv_ptp_coordinate_params_t params;

    printf("=== NETIVEX - PTP COORDINATE PARAMETERS ===\n\n");

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("Open robot");
        return 1;
    }

    if (nv_dobot_ptp_get_coordinate_params(robot, &params) < 0) {

        perror("Get coordinate parameters");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("--- CURRENT PARAMETERS ---\n\n");

    printf("XYZ velocity:     %8.2f mm/s\n", params.xyz_velocity);

    printf("R velocity:       %8.2f deg/s\n", params.r_velocity);

    printf("XYZ acceleration: %8.2f mm/s^2\n", params.xyz_acceleration);

    printf("R acceleration:   %8.2f deg/s^2\n", params.r_acceleration);

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    return 0;
}
