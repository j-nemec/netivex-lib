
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

#define PORT "/dev/ttyUSB0"

#define CMD_GET_POSE       0x0A
#define CMD_ALARMS         0x14
#define CMD_PTP_COMMON     0x53
#define CMD_PTP            0x54

#define CMD_QUEUE_START    0xF0
#define CMD_QUEUE_STOP     0xF1
#define CMD_QUEUE_FORCE    0xF2
#define CMD_QUEUE_CLEAR    0xF5
#define CMD_QUEUE_INDEX    0xF6

#define PTP_MOVJ_XYZ       0x01

#define MOVE_DISTANCE      10.0f
#define POSITION_TOLERANCE 0.5f
#define ANGLE_TOLERANCE    0.5f
#define MOVE_TIMEOUT       60.0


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

} DobotPose;


/*
 * Monotonni cas v sekundach.
 */
double monotonic_time(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);

    return (double)ts.tv_sec +
    (double)ts.tv_nsec / 1e9;
}


/*
 * Vypis komunikacniho ramce.
 */
void print_frame(const char *label,
                 const uint8_t *data,
                 size_t length)
{
    printf("%s: ", label);

    for (size_t i = 0; i < length; i++)
        printf("%02X ", data[i]);

    printf("\n");
}


/*
 * Otevreni serioveho portu.
 */
int serial_open(void)
{
    struct termios config;

    int fd = open(PORT, O_RDWR | O_NOCTTY);

    if (fd < 0)
    {
        perror("open");
        return -1;
    }

    int flags = TIOCM_DTR | TIOCM_RTS;

    if (ioctl(fd, TIOCMBIC, &flags) < 0)
        goto error;

    if (tcgetattr(fd, &config) < 0)
        goto error;

    cfmakeraw(&config);

    cfsetispeed(&config, B115200);
    cfsetospeed(&config, B115200);

    config.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
    config.c_cflag |= CS8 | CLOCAL | CREAD;

    config.c_cflag &= ~(CRTSCTS | HUPCL);
    config.c_iflag &= ~(IXON | IXOFF | IXANY);

    config.c_cc[VMIN] = 0;
    config.c_cc[VTIME] = 10;

    if (tcsetattr(fd, TCSANOW, &config) < 0)
        goto error;

    if (ioctl(fd, TIOCMBIC, &flags) < 0)
        goto error;

    tcflush(fd, TCIFLUSH);

    return fd;

    error:

    perror("serial_open");
    close(fd);

    return -1;
}


/*
 * Vypocet checksumu.
 */
uint8_t checksum(const uint8_t *data,
                 size_t length)
{
    uint8_t sum = 0;

    for (size_t i = 0; i < length; i++)
        sum += data[i];

    return (uint8_t)(0 - sum);
}


/*
 * Kodovani float32 Little Endian.
 */
void encode_float(uint8_t *data, float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));

    data[0] = (uint8_t)(bits);
    data[1] = (uint8_t)(bits >> 8);
    data[2] = (uint8_t)(bits >> 16);
    data[3] = (uint8_t)(bits >> 24);
}


/*
 * Dekodovani float32 Little Endian.
 */
float decode_float(const uint8_t *data)
{
    uint32_t bits =
    (uint32_t)data[0]
    | (uint32_t)data[1] << 8
    | (uint32_t)data[2] << 16
    | (uint32_t)data[3] << 24;

    float value;

    memcpy(&value, &bits, sizeof(value));

    return value;
}


/*
 * Dekodovani 64bitoveho indexu fronty.
 */
uint64_t decode_uint64(const uint8_t *data)
{
    uint64_t value = 0;

    for (int i = 0; i < 8; i++)
    {
        value |= (uint64_t)data[i] << (8 * i);
    }

    return value;
}


/*
 * Odeslani vsech bajtu.
 */
int write_all(int fd,
              const uint8_t *data,
              size_t length)
{
    size_t sent = 0;

    while (sent < length)
    {
        ssize_t n = write(fd,
                          data + sent,
                          length - sent);

        if (n < 0 && errno == EINTR)
            continue;

        if (n <= 0)
            return -1;

        sent += (size_t)n;
    }

    return 0;
}


/*
 * Prijem pozadovaneho poctu bajtu.
 */
int read_all(int fd,
             uint8_t *data,
             size_t length)
{
    size_t received = 0;

    while (received < length)
    {
        ssize_t n = read(fd,
                         data + received,
                         length - received);

        if (n < 0 && errno == EINTR)
            continue;

        if (n <= 0)
            return -1;

        received += (size_t)n;
    }

    return 0;
}


/*
 * Prijem kompletniho ramce.
 */
int receive_frame(int fd,
                  uint8_t *rx,
                  size_t capacity)
{
    if (capacity < 6)
        return -1;

    if (read_all(fd, rx, 3) < 0)
    {
        printf("Timeout hlavicky.\n");
        return -1;
    }

    if (rx[0] != 0xAA ||
        rx[1] != 0xAA ||
        rx[2] < 2)
    {
        printf("Neplatna hlavicka.\n");
        return -1;
    }

    size_t total = (size_t)rx[2] + 4;

    if (total > capacity)
        return -1;

    if (read_all(fd, rx + 3, total - 3) < 0)
    {
        printf("Nekompletni ramec.\n");
        return -1;
    }

    print_frame("RX", rx, total);

    if (checksum(rx + 3, total - 3) != 0)
    {
        printf("Checksum: CHYBA\n");
        return -1;
    }

    printf("Checksum: OK\n");

    return (int)total;
}


/*
 * Univerzalni komunikacni funkce.
 *
 * Sestavi ramec, odesle jej a overi odpoved.
 */
int transaction(int fd,
                uint8_t id,
                uint8_t ctrl,
                const uint8_t *params,
                size_t params_length,
                uint8_t *rx,
                size_t expected_length)
{
    uint8_t tx[259];

    if (params_length > 253 ||
        expected_length > 259)
        return -1;

    size_t total = params_length + 6;

    tx[0] = 0xAA;
    tx[1] = 0xAA;
    tx[2] = (uint8_t)(params_length + 2);
    tx[3] = id;
    tx[4] = ctrl;

    if (params_length > 0)
        memcpy(tx + 5, params, params_length);

    tx[total - 1] =
    checksum(tx + 3, params_length + 2);

    print_frame("TX", tx, total);

    if (write_all(fd, tx, total) < 0)
        return -1;

    int length = receive_frame(fd, rx, 259);

    if (length != (int)expected_length ||
        rx[3] != id ||
        rx[4] != ctrl)
    {
        printf("Neocekavana odpoved robota.\n");
        return -1;
    }

    return 0;
}


/*
 * Cteni aktualni polohy.
 */
int get_pose(int fd, DobotPose *pose)
{
    uint8_t rx[259];

    if (transaction(fd,
        CMD_GET_POSE,
        0x00,
        NULL,
        0,
        rx,
        38) < 0)
        return -1;

    pose->x  = decode_float(rx + 5);
    pose->y  = decode_float(rx + 9);
    pose->z  = decode_float(rx + 13);
    pose->r  = decode_float(rx + 17);

    pose->j1 = decode_float(rx + 21);
    pose->j2 = decode_float(rx + 25);
    pose->j3 = decode_float(rx + 29);
    pose->j4 = decode_float(rx + 33);

    if (!isfinite(pose->x)  ||
        !isfinite(pose->y)  ||
        !isfinite(pose->z)  ||
        !isfinite(pose->r)  ||
        !isfinite(pose->j1) ||
        !isfinite(pose->j2) ||
        !isfinite(pose->j3) ||
        !isfinite(pose->j4))
        return -1;

    return 0;
}


/*
 * Vypis aktualni polohy.
 */
void print_pose(const DobotPose *pose)
{
    printf("X: %8.3f mm\n", pose->x);
    printf("Y: %8.3f mm\n", pose->y);
    printf("Z: %8.3f mm\n", pose->z);
    printf("R: %8.3f deg\n", pose->r);

    printf("J1: %8.3f deg\n", pose->j1);
    printf("J2: %8.3f deg\n", pose->j2);
    printf("J3: %8.3f deg\n", pose->j3);
    printf("J4: %8.3f deg\n", pose->j4);
}


/*
 * Kontrola alarmu.
 *
 *  0 = bez alarmu
 *  1 = aktivni alarm
 * -1 = chyba komunikace
 */
int check_alarms(int fd)
{
    uint8_t rx[259];

    if (transaction(fd,
        CMD_ALARMS,
        0x00,
        NULL,
        0,
        rx,
        22) < 0)
        return -1;

    int active = 0;

    for (int i = 0; i < 16; i++)
    {
        for (int bit = 0; bit < 8; bit++)
        {
            if (rx[5 + i] & (1u << bit))
            {
                printf("ALARM: 0x%02X\n",
                       i * 8 + bit);

                active = 1;
            }
        }
    }

    if (!active)
        printf("Alarmy: zadne\n");

    return active;
}


/*
 * Nastaveni procentualni rychlosti.
 */
int set_speed(int fd,
              float velocity,
              float acceleration)
{
    uint8_t params[8];
    uint8_t rx[259];

    encode_float(params, velocity);
    encode_float(params + 4, acceleration);

    if (transaction(fd,
        CMD_PTP_COMMON,
        0x01,
        params,
        sizeof(params),
                    rx,
                    6) < 0)
        return -1;

    /* Zpetne overeni nastavenych hodnot. */

    if (transaction(fd,
        CMD_PTP_COMMON,
        0x00,
        NULL,
        0,
        rx,
        14) < 0)
        return -1;

    float actual_v = decode_float(rx + 5);
    float actual_a = decode_float(rx + 9);

    if (!isfinite(actual_v) ||
        !isfinite(actual_a) ||
        fabsf(actual_v - velocity) > 0.001f ||
        fabsf(actual_a - acceleration) > 0.001f)
        return -1;

    return 0;
}


/*
 * Rizeni fronty prikazu.
 */
int queue_command(int fd, uint8_t id)
{
    uint8_t rx[259];

    return transaction(fd,
                       id,
                       0x01,
                       NULL,
                       0,
                       rx,
                       6);
}


/*
 * Cteni aktualniho indexu fronty.
 */
int get_queue_index(int fd, uint64_t *index)
{
    uint8_t rx[259];

    if (transaction(fd,
        CMD_QUEUE_INDEX,
        0x00,
        NULL,
        0,
        rx,
        14) < 0)
        return -1;

    *index = decode_uint64(rx + 5);

    return 0;
}


/*
 * Univerzalni PTP pohyb.
 */
int ptp_move(int fd,
             uint8_t mode,
             float x,
             float y,
             float z,
             float r,
             uint64_t *index)
{
    uint8_t params[17];
    uint8_t rx[259];

    if (!isfinite(x) ||
        !isfinite(y) ||
        !isfinite(z) ||
        !isfinite(r))
        return -1;

    params[0] = mode;

    encode_float(params + 1,  x);
    encode_float(params + 5,  y);
    encode_float(params + 9,  z);
    encode_float(params + 13, r);

    if (transaction(fd,
        CMD_PTP,
        0x03,
        params,
        sizeof(params),
                    rx,
                    14) < 0)
        return -1;

    *index = decode_uint64(rx + 5);

    return 0;
}


/*
 * Kloubovy pohyb do kartezske pozice.
 */
int move_joint(int fd,
               float x,
               float y,
               float z,
               float r,
               uint64_t *index)
{
    return ptp_move(fd,
                    PTP_MOVJ_XYZ,
                    x, y, z, r,
                    index);
}


/*
 * Cekani na dokonceni pohybu.
 */
int wait_for_completion(int fd,
                        uint64_t target_index,
                        double timeout)
{
    double start = monotonic_time();

    while (monotonic_time() - start < timeout)
    {
        uint64_t current_index;
        DobotPose pose;

        if (check_alarms(fd) != 0)
        {
            printf("Pohyb prerusen: alarm nebo chyba.\n");
            return -1;
        }

        if (get_queue_index(fd, &current_index) < 0)
            return -1;

        if (get_pose(fd, &pose) < 0)
            return -1;

        printf("\n--- MOTION STATUS ---\n");

        printf("Cas: %.2f s\n",
               monotonic_time() - start);

        printf("Index: %" PRIu64 " / %" PRIu64 "\n",
               current_index,
               target_index);

        printf("X: %.3f  Y: %.3f  Z: %.3f  R: %.3f\n",
               pose.x,
               pose.y,
               pose.z,
               pose.r);

        if (current_index == target_index)
        {
            printf("Pohyb dokoncen podle fronty.\n");
            return 0;
        }

        if (current_index > target_index)
        {
            printf("Neocekavany index fronty.\n");
            return -1;
        }

        usleep(200000);
    }

    printf("TIMEOUT: pohyb nebyl dokoncen.\n");

    return -1;
}


/*
 * Pokus o vynucene zastaveni pri chybe.
 *
 * Nejedna se o bezpecnostni nouzove zastaveni.
 */
void abort_motion(int fd)
{
    printf("\n--- FORCE STOP ---\n");

    tcflush(fd, TCIFLUSH);

    if (queue_command(fd, CMD_QUEUE_FORCE) < 0)
    {
        printf("VAROVANI: zastaveni nepotvrzeno!\n");
        printf("Pouzij fyzicke zastaveni robota.\n");
        return;
    }

    if (queue_command(fd, CMD_QUEUE_CLEAR) < 0)
        printf("Vymazani fronty nepotvrzeno.\n");
}


/*
 * Hlavni program.
 */
int main(void)
{
    _Static_assert(sizeof(float) == 4,
                   "Je vyzadovan 32bitovy float.");

    DobotPose start;
    DobotPose target;
    DobotPose actual;

    uint64_t target_index;
    uint64_t initial_index;

    char input[32];

    int result = 1;

    printf("=== DOBOT PTP MOVJ TEST ===\n\n");

    int fd = serial_open();

    if (fd < 0)
        return 1;

    printf("Dobot pripojen.\n");


    /*
     * 1. Kontrola alarmu.
     */
    printf("\n--- CHECK ALARMS ---\n");

    if (check_alarms(fd) != 0)
        goto finish;


    /*
     * 2. Cteni vychozi polohy.
     */
    printf("\n--- GET START POSE ---\n");

    if (get_pose(fd, &start) < 0)
        goto finish;

    print_pose(&start);


    /*
     * 3. Vypocet cilove polohy.
     */
    target = start;
    target.z += MOVE_DISTANCE;

    printf("\n--- TARGET POSE ---\n");

    printf("X: %.3f mm\n", target.x);
    printf("Y: %.3f mm\n", target.y);
    printf("Z: %.3f mm\n", target.z);
    printf("R: %.3f deg\n", target.r);

    printf("\nRobot se presune do bodu Z + 10 mm.\n");
    printf("MOVJ nemusi opisovat primku.\n");
    printf("Over volny prostor a dosazitelnost cile.\n");
    printf("Stavajici fronta bude vymazana.\n");
    printf("Pro spusteni napis ANO a stiskni ENTER.\n");

    if (fgets(input, sizeof(input), stdin) == NULL ||
        strcmp(input, "ANO\n") != 0)
    {
        printf("Pohyb zrusen.\n");
        goto finish;
    }


    /*
     * 4. Priprava fronty.
     */
    printf("\n--- STOP QUEUE ---\n");

    if (queue_command(fd, CMD_QUEUE_STOP) < 0)
        goto motion_error;

    printf("\n--- CLEAR QUEUE ---\n");

    if (queue_command(fd, CMD_QUEUE_CLEAR) < 0)
        goto motion_error;


    /*
     * 5. Nastaveni rychlosti a akcelerace.
     */
    printf("\n--- SET SPEED ---\n");

    if (set_speed(fd, 30.0f, 20.0f) < 0)
        goto motion_error;

    printf("Rychlost: 30 %%\n");
    printf("Akcelerace: 20 %%\n");


    /*
     * 6. Kontrola, zda se robot mezitim nepohnul.
     */
    if (get_pose(fd, &actual) < 0)
        goto motion_error;

    if (fabsf(actual.x - start.x) > POSITION_TOLERANCE ||
        fabsf(actual.y - start.y) > POSITION_TOLERANCE ||
        fabsf(actual.z - start.z) > POSITION_TOLERANCE ||
        fabsf(actual.r - start.r) > ANGLE_TOLERANCE)
    {
        printf("Vychozi poloha se zmenila.\n");
        goto motion_error;
    }

    if (check_alarms(fd) != 0)
        goto motion_error;

    if (get_queue_index(fd, &initial_index) < 0)
        goto motion_error;


    /*
     * 7. Zarazeni pohybu do fronty.
     */
    printf("\n--- QUEUE MOVJ ---\n");

    if (move_joint(fd,
        target.x,
        target.y,
        target.z,
        target.r,
        &target_index) < 0)
        goto motion_error;

    printf("Index prikazu: %" PRIu64 "\n",
           target_index);

    if (target_index <= initial_index)
    {
        printf("Neocekavany cilovy index.\n");
        goto motion_error;
    }


    /*
     * 8. Spusteni pohybu.
     */
    printf("\n--- START QUEUE ---\n");

    if (queue_command(fd, CMD_QUEUE_START) < 0)
        goto motion_error;


    /*
     * 9. Cekani na dokonceni.
     */
    if (wait_for_completion(fd,
        target_index,
        MOVE_TIMEOUT) < 0)
        goto motion_error;


    /*
     * 10. Kontrola vysledne polohy.
     */
    printf("\n--- GET FINAL POSE ---\n");

    if (get_pose(fd, &actual) < 0)
        goto motion_error;

    print_pose(&actual);

    if (check_alarms(fd) != 0)
        goto motion_error;


    /*
     * 11. Vypocet polohove odchylky.
     */
    float dx = actual.x - target.x;
    float dy = actual.y - target.y;
    float dz = actual.z - target.z;

    float dr = remainderf(actual.r - target.r,
                          360.0f);

    float error = sqrtf(dx * dx +
    dy * dy +
    dz * dz);

    printf("\n--- POSITION ERROR ---\n");

    printf("dX: %.4f mm\n", dx);
    printf("dY: %.4f mm\n", dy);
    printf("dZ: %.4f mm\n", dz);
    printf("dR: %.4f deg\n", dr);

    printf("Prostorova odchylka: %.4f mm\n",
           error);

    if (error > POSITION_TOLERANCE ||
        fabsf(dr) > ANGLE_TOLERANCE)
    {
        printf("TEST: FAILED - odchylka polohy.\n");
        goto motion_error;
    }


    /*
     * 12. Zastaveni prazdne fronty.
     */
    printf("\n--- STOP QUEUE ---\n");

    if (queue_command(fd, CMD_QUEUE_STOP) < 0)
        goto motion_error;

    printf("\nTEST: OK\n");

    result = 0;

    goto finish;


    motion_error:

    abort_motion(fd);

    printf("\nTEST: FAILED\n");


    finish:

    close(fd);

    printf("\nDobot odpojen.\n");

    return result;
}
