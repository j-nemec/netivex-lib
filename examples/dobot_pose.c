#include <stdio.h>
#include "netivex.h"

int main(void)
{
    nv_dobot_t *robot = NULL;
    nv_pose_t pose;

    if (nv_dobot_open(&robot, "/dev/ttyUSB0") < 0) {
        perror("Dobot open");
        return 1;
    }

    if (nv_dobot_get_pose(robot, &pose) < 0) {
        perror("GetPose");
        nv_dobot_close(&robot);
        return 1;
    }

    printf("X  = %.3f mm\n", pose.x);
    printf("Y  = %.3f mm\n", pose.y);
    printf("Z  = %.3f mm\n", pose.z);
    printf("R  = %.3f deg\n", pose.r);

    printf("J1 = %.3f deg\n", pose.j1);
    printf("J2 = %.3f deg\n", pose.j2);
    printf("J3 = %.3f deg\n", pose.j3);
    printf("J4 = %.3f deg\n", pose.j4);

    if (nv_dobot_close(&robot) < 0) {
        perror("Dobot close");
        return 1;
    }

    return 0;
}
