#ifndef NETIVEX_H
#define NETIVEX_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct nv_dobot nv_dobot_t;

typedef struct
{
    float x;
    float y;
    float z;
    float r;

    float j1;
    float j2;
    float j3;
    float j4;

} nv_pose_t;

int nv_dobot_open(nv_dobot_t **robot, const char *device);
int nv_dobot_close(nv_dobot_t **robot);
int nv_dobot_get_pose(nv_dobot_t *robot, nv_pose_t *pose);

#ifdef __cplusplus
}
#endif

#endif
