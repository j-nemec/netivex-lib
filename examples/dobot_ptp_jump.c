#include <stdio.h>
#include "netivex.h"

int main(void) {
    nv_dobot_t *robot = NULL;
    nv_ptp_jump_params_t params;

    printf("=== NETIVEX - PTP JUMP PARAMETERS ===\n\n");

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("Open robot");
        return 1;
    }

    if (nv_dobot_ptp_get_jump_params(robot, &params) < 0) {
        perror("Get JUMP parameters");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("--- CURRENT PARAMETERS ---\n");
    printf("Jump height: %.2f mm\n", params.jump_height_mm);
    printf("Z limit:     %.2f mm\n", params.z_limit_mm);

    if (nv_dobot_close(&robot) < 0) {
        perror("Close robot");
        return 1;
    }

    return 0;
}
