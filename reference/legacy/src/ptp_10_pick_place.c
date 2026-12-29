#define _DEFAULT_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <signal.h>

#define PORT "/dev/ttyUSB0"
#define CSV_FILE "ptp_10_pick_place.csv"
#define MOVE_DISTANCE 20.0f
#define MOVE_TIMEOUT 60.0
#define POSITION_TOLERANCE 0.5f
#define ANGLE_TOLERANCE 0.5f
#define PTP_MOVL_INC 0x07

typedef struct { float x,y,z,r,j1,j2,j3,j4; } DobotPose;
static volatile sig_atomic_t interrupted = 0;
static void on_signal(int sig) { (void)sig; interrupted = 1; }
static double now(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}
static int serial_open(void) {
    int fd = open(PORT, O_RDWR | O_NOCTTY);
    if (fd < 0) { perror("open"); return -1; }
    struct termios c;
    int flags = TIOCM_DTR | TIOCM_RTS;
    if (ioctl(fd,TIOCMBIC,&flags)<0 || tcgetattr(fd,&c)<0) goto fail;
    cfmakeraw(&c);
    cfsetispeed(&c,B115200); cfsetospeed(&c,B115200);
    c.c_cflag &= ~(PARENB|CSTOPB|CSIZE|CRTSCTS|HUPCL);
    c.c_cflag |= CS8|CLOCAL|CREAD;
    c.c_iflag &= ~(IXON|IXOFF|IXANY);
    c.c_cc[VMIN]=0; c.c_cc[VTIME]=10;
    if (tcsetattr(fd,TCSANOW,&c)<0 || ioctl(fd,TIOCMBIC,&flags)<0 || tcflush(fd,TCIFLUSH)<0) goto fail;
    return fd;
fail: perror("serial_open"); close(fd); return -1;
}
static uint8_t checksum(const uint8_t *p,size_t n) {
    uint8_t s=0; for(size_t i=0;i<n;i++) s+=p[i]; return (uint8_t)(0-s);
}
static void encode_float(uint8_t *p,float v) {
    uint32_t b; memcpy(&b,&v,4);
    for(int i=0;i<4;i++) p[i]=(uint8_t)(b>>(8*i));
}
static float decode_float(const uint8_t *p) {
    uint32_t b=0; float v;
    for(int i=0;i<4;i++) b|=(uint32_t)p[i]<<(8*i);
    memcpy(&v,&b,4); return v;
}
static uint64_t decode_index(const uint8_t *p) {
    uint64_t v=0; for(int i=0;i<8;i++) v|=(uint64_t)p[i]<<(8*i); return v;
}
static void print_frame(const char *label,const uint8_t *p,size_t n) {
    printf("%s: ",label); for(size_t i=0;i<n;i++) printf("%02X ",p[i]); puts("");
}
static int transfer_all(int fd,uint8_t *p,size_t n,int writing) {
    size_t done=0;
    while(done<n) {
        ssize_t k=writing?write(fd,p+done,n-done):read(fd,p+done,n-done);
        if(k<0 && errno==EINTR) continue;
        if(k<=0) return -1;
        done+=(size_t)k;
    }
    return 0;
}
static int transaction(int fd,uint8_t id,uint8_t ctrl,const uint8_t *params,size_t n,uint8_t rx[259],size_t expected,int verbose) {
    uint8_t tx[259]={0xAA,0xAA,0,id,ctrl};
    if(n>253) return -1;
    tx[2]=(uint8_t)(n+2);
    if(n) memcpy(tx+5,params,n);
    tx[n+5]=checksum(tx+3,n+2);
    if(verbose) print_frame("TX",tx,n+6);
    if(transfer_all(fd,tx,n+6,1)<0 || transfer_all(fd,rx,3,0)<0) goto fail;
    if(rx[0]!=0xAA || rx[1]!=0xAA || rx[2]<2) goto fail;
    size_t total=(size_t)rx[2]+4;
    if(transfer_all(fd,rx+3,total-3,0)<0) goto fail;
    if(verbose) print_frame("RX",rx,total);
    if(total!=expected || rx[3]!=id || rx[4]!=ctrl || checksum(rx+3,total-3)!=0) goto fail;
    return 0;
fail: fprintf(stderr,"Chyba komunikace ID 0x%02X\n",id); return -1;
}
static int get_pose(int fd,DobotPose *p) {
    uint8_t rx[259]; float v[8];
    if(transaction(fd,0x0A,0,NULL,0,rx,38,0)<0) return -1;
    for(int i=0;i<8;i++) { v[i]=decode_float(rx+5+4*i); if(!isfinite(v[i])) return -1; }
    *p=(DobotPose){v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7]}; return 0;
}
static int check_alarms(int fd) {
    uint8_t rx[259]; int active=0;
    if(transaction(fd,0x14,0,NULL,0,rx,22,0)<0) return -1;
    for(int i=0;i<16;i++) for(int b=0;b<8;b++) if(rx[5+i]&(1u<<b)) { printf("ALARM: 0x%02X\n",i*8+b); active=1; }
    return active;
}
static int queue_command(int fd,uint8_t id) {
    uint8_t rx[259]; return transaction(fd,id,1,NULL,0,rx,6,1);
}
static int get_queue_index(int fd,uint64_t *index) {
    uint8_t rx[259]; if(transaction(fd,0xF6,0,NULL,0,rx,14,0)<0) return -1;
    *index=decode_index(rx+5); return 0;
}
static int set_speed(int fd,float v,float a) {
    uint8_t p[8],rx[259]; encode_float(p,v); encode_float(p+4,a);
    if(transaction(fd,0x53,1,p,8,rx,6,1)<0 || transaction(fd,0x53,0,NULL,0,rx,14,1)<0) return -1;
    float av=decode_float(rx+5),aa=decode_float(rx+9);
    return isfinite(av)&&isfinite(aa)&&fabsf(av-v)<0.001f&&fabsf(aa-a)<0.001f?0:-1;
}
static int ptp_move(int fd,uint8_t mode,const DobotPose *p,uint64_t *index) {
    uint8_t params[17],rx[259]; params[0]=mode;
    encode_float(params+1,p->x); encode_float(params+5,p->y);
    encode_float(params+9,p->z); encode_float(params+13,p->r);
    if(transaction(fd,0x54,3,params,17,rx,14,1)<0) return -1;
    *index=decode_index(rx+5); return 0;
}
static float distance(const DobotPose *a,const DobotPose *b) {
    return hypotf(hypotf(a->x-b->x,a->y-b->y),a->z-b->z);
}
static int log_sample(FILE *csv,double t,const DobotPose *p,uint64_t index) {
    if(fprintf(csv,"%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%" PRIu64 "\n",t,p->x,p->y,p->z,p->r,p->j1,p->j2,p->j3,p->j4,index)<0) return -1;
    return fflush(csv);
}
static int suction(int fd, uint8_t enable, uint8_t on) {
    uint8_t params[2]={enable,on},rx[259];
    if(transaction(fd,0x3E,1,params,2,rx,6,1)<0 ||
       transaction(fd,0x3E,0,NULL,0,rx,8,1)<0) return -1;
    return rx[5]==enable && rx[6]==on ? 0 : -1;
}
static int pause_checked(int fd) {
    double start=now();
    while(!interrupted && now()-start<1.0) {
        if(check_alarms(fd)!=0) return -1;
        usleep(100000);
    }
    return interrupted ? -1 : 0;
}
static int move_checked(int fd,const DobotPose *delta,const DobotPose *target,FILE *csv,double t0) {
    uint64_t initial,index,current;
    DobotPose p;
    if(interrupted || check_alarms(fd)!=0 || get_queue_index(fd,&initial)<0 ||
       ptp_move(fd,PTP_MOVL_INC,delta,&index)<0 || index<=initial) return -1;
    double begin=now();
    while(!interrupted && now()-begin<MOVE_TIMEOUT) {
        if(check_alarms(fd)!=0 || get_queue_index(fd,&current)<0 || get_pose(fd,&p)<0) return -1;
        if(current<initial || current>index || log_sample(csv,now()-t0,&p,current)<0) return -1;
        printf("t=%.3f X=%.3f Y=%.3f Z=%.3f index=%" PRIu64 "/%" PRIu64 "\n",now()-t0,p.x,p.y,p.z,current,index);
        if(current==index) {
            float error=distance(&p,target);
            printf("Odchylka bodu: %.6f mm\n",error);
            return !interrupted && error<=POSITION_TOLERANCE && fabsf(remainderf(p.r-target->r,360))<=ANGLE_TOLERANCE ? 0 : -1;
        }
        usleep(100000);
    }
    return -1;
}
static void abort_motion(int fd) {
    puts("--- FORCE STOP ---"); tcflush(fd,TCIFLUSH);
    if(queue_command(fd,0xF2)<0) { puts("Zastaveni nepotvrzeno! Pouzij fyzicke zastaveni."); return; }
    if(queue_command(fd,0xF5)<0) puts("Vymazani fronty nepotvrzeno.");
}
int main(void) {
    _Static_assert(sizeof(float)==4,"32bit float required");
    struct sigaction sa={0}; sa.sa_handler=on_signal; sigemptyset(&sa.sa_mask);
    sigaction(SIGINT,&sa,NULL); sigaction(SIGTERM,&sa,NULL);
    const DobotPose delta[5]={{.z=-10},{.z=10},{.x=MOVE_DISTANCE},{.z=-10},{.z=10}};
    DobotPose start,actual,target[5],point;
    uint64_t initial;
    FILE *csv=NULL; int result=1; char input[32];
    int fd=serial_open(); if(fd<0) return 1;
    puts("=== DOBOT PTP PICK PLACE DRY RUN ===");
    if(check_alarms(fd)!=0 || get_pose(fd,&start)<0) goto finish;
    point=start;
    printf("START: X=%.3f Y=%.3f Z=%.3f R=%.3f\n",start.x,start.y,start.z,start.r);
    for(int i=0;i<5;i++) {
        point.x+=delta[i].x; point.z+=delta[i].z; target[i]=point;
        printf("Bod %d: X=%.3f Y=%.3f Z=%.3f R=%.3f\n",i+1,point.x,point.y,point.z,point.r);
    }
    puts("TEST BEZ PREDMETU. Over volny prostor cele trajektorie i ramene, zejmena sestup 10 mm.");
    puts("Robot musi stat, byt kalibrovan a ostatni aplikace odpojeny. Fronta bude vymazana, CSV prepsano. Napis ANO.");
    if(!fgets(input,sizeof(input),stdin)||strcmp(input,"ANO\n")||interrupted) goto finish;
    csv=fopen(CSV_FILE,"w"); if(!csv) { perror("CSV"); goto finish; }
    if(fputs("time,x,y,z,r,j1,j2,j3,j4,queue_index\n",csv)==EOF || fflush(csv)!=0) goto finish;
    if(queue_command(fd,0xF1)<0 || queue_command(fd,0xF5)<0 || set_speed(fd,30,20)<0 || suction(fd,1,0)<0) goto motion_error;
    if(get_pose(fd,&actual)<0 || distance(&actual,&start)>0.01f || fabsf(remainderf(actual.r-start.r,360))>0.01f || check_alarms(fd)!=0 || get_queue_index(fd,&initial)<0 || interrupted) goto motion_error;
    if(log_sample(csv,0,&actual,initial)<0) goto motion_error;
    double t0=now();
    if(queue_command(fd,0xF0)<0) goto motion_error;
    for(int i=0;i<5;i++) {
        printf("--- POHYB %d ---\n",i+1);
        if(move_checked(fd,&delta[i],&target[i],csv,t0)<0) goto motion_error;
        if(i==0 || i==3) {
            if(interrupted || check_alarms(fd)!=0) goto motion_error;
            printf("--- SUCTION %s ---\n",i==0?"ON":"OFF");
            if(suction(fd,1,i==0)<0 || pause_checked(fd)<0) goto motion_error;
        }
    }
    if(interrupted || queue_command(fd,0xF1)<0 || suction(fd,0,0)<0 || check_alarms(fd)!=0 || get_pose(fd,&actual)<0) goto motion_error;
    printf("KONEC: X=%.6f Y=%.6f Z=%.6f R=%.6f\n",actual.x,actual.y,actual.z,actual.r);
    printf("Odchylka cile: %.6f mm\n",distance(&actual,&target[4]));
    if(distance(&actual,&target[4])>POSITION_TOLERANCE || fabsf(remainderf(actual.r-target[4].r,360))>ANGLE_TOLERANCE || interrupted) goto motion_error;
    result=0; goto finish;
motion_error:
    abort_motion(fd);
    puts("Stav prisavky pri chybe muze zustat nezmenen. Zkontroluj robot rucne.");
finish:
    if(csv && fclose(csv)!=0) result=1;
    close(fd); puts(result?"TEST: FAILED nebo zrusen":"TEST: OK");
    if(csv) printf("CSV: %s\n",CSV_FILE);
    return result;
}
