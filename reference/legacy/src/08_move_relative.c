#define _DEFAULT_SOURCE

#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <time.h>
#include <string.h>
#include <math.h>

#define DEVICE "/dev/ttyUSB0"
#define COMMAND_TIMEOUT 60
#define POSITION_TOLERANCE 0.5f
#define ROTATION_TOLERANCE 0.5f


// Struktura kartézské polohy robota
typedef struct {
    float x;
    float y;
    float z;
    float r;
} Pose;


// Otevření a konfigurace sériového portu
int open_dobot(void)
{
    struct termios tty;
    int modem = TIOCM_DTR | TIOCM_RTS;

    int fd = open(DEVICE, O_RDWR | O_NOCTTY);

    if (fd < 0) {
        perror("open");
        return -1;
    }

    if (ioctl(fd, TIOCMBIC, &modem) < 0)
        goto error;

    if (tcgetattr(fd, &tty) < 0)
        goto error;

    cfmakeraw(&tty);

    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    tty.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
    tty.c_cflag |= CS8 | CLOCAL | CREAD;
    tty.c_cflag &= ~(CRTSCTS | HUPCL);

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 10;

    if (tcsetattr(fd, TCSANOW, &tty) < 0)
        goto error;

    if (ioctl(fd, TIOCMBIC, &modem) < 0)
        goto error;

    tcflush(fd, TCIOFLUSH);

    return fd;

error:
    perror("Konfigurace portu");
    close(fd);
    return -1;
}


// Výpis komunikačního rámce
void print_frame(const char *label,
                 const uint8_t *data, int length)
{
    printf("%s: ", label);

    for (int i = 0; i < length; i++)
        printf("%02X ", data[i]);

    printf("\n");
}


// Univerzální odeslání a příjem rámce
int exchange(int fd, uint8_t id, uint8_t ctrl,
             const uint8_t *params, int param_len,
             uint8_t *rx)
{
    uint8_t tx[259];

    if (param_len < 0 || param_len > 253)
        return -1;

    tx[0] = 0xAA;
    tx[1] = 0xAA;
    tx[2] = param_len + 2;
    tx[3] = id;
    tx[4] = ctrl;

    for (int i = 0; i < param_len; i++)
        tx[5 + i] = params[i];

    int tx_len = param_len + 6;

    // Výpočet kontrolního součtu
    uint8_t checksum = 0;

    for (int i = 3; i < tx_len - 1; i++)
        checksum += tx[i];

    tx[tx_len - 1] = (uint8_t)(-checksum);

    print_frame("TX", tx, tx_len);

    if (write(fd, tx, tx_len) != tx_len) {
        fprintf(stderr, "Chyba odesilani.\n");
        return -1;
    }

    int total = 0;
    int expected = 3;

    // Příjem odpovědi
    while (total < expected) {

        int n = read(fd, rx + total,
                     expected - total);

        if (n <= 0) {
            fprintf(stderr, "Chyba nebo timeout.\n");
            return -1;
        }

        total += n;

        if (total == 3 && expected == 3) {

            if (rx[0] != 0xAA ||
                rx[1] != 0xAA ||
                rx[2] < 2) {

                fprintf(stderr, "Neplatna hlavicka.\n");
                return -1;
            }

            expected = rx[2] + 4;
        }
    }

    print_frame("RX", rx, total);

    // Kontrola kontrolního součtu
    checksum = 0;

    for (int i = 3; i < total; i++)
        checksum += rx[i];

    if (checksum != 0) {
        fprintf(stderr, "Neplatny checksum.\n");
        return -1;
    }

    // Kontrola ID a CTRL
    if (rx[3] != id || rx[4] != ctrl) {
        fprintf(stderr, "Neocekavana odpoved.\n");
        return -1;
    }

    return total;
}


// Dekódování uint64_t Little Endian
uint64_t decode_uint64(const uint8_t *data)
{
    uint64_t value = 0;

    for (int i = 0; i < 8; i++)
        value |= (uint64_t)data[i] << (8 * i);

    return value;
}


// Dekódování float Little Endian
float decode_float(const uint8_t *data)
{
    uint32_t value = 0;
    float result;

    for (int i = 0; i < 4; i++)
        value |= (uint32_t)data[i] << (8 * i);

    memcpy(&result, &value, sizeof(result));

    return result;
}


// Kódování float Little Endian
void encode_float(uint8_t *data, float value)
{
    uint32_t raw;

    memcpy(&raw, &value, sizeof(raw));

    for (int i = 0; i < 4; i++)
        data[i] = (uint8_t)(raw >> (8 * i));
}


// Výpis kartézské polohy
void print_pose(const Pose *pose)
{
    printf("X: %.3f mm\n", pose->x);
    printf("Y: %.3f mm\n", pose->y);
    printf("Z: %.3f mm\n", pose->z);
    printf("R: %.3f deg\n", pose->r);
}


// Čtení aktuální polohy
int get_pose(int fd, Pose *pose)
{
    uint8_t rx[259];

    if (exchange(fd, 0x0A, 0x00,
                 NULL, 0, rx) != 38)
        return -1;

    pose->x = decode_float(rx + 5);
    pose->y = decode_float(rx + 9);
    pose->z = decode_float(rx + 13);
    pose->r = decode_float(rx + 17);

    if (!isfinite(pose->x) ||
        !isfinite(pose->y) ||
        !isfinite(pose->z) ||
        !isfinite(pose->r))
        return -1;

    return 0;
}


// Kontrola aktivních alarmů
int get_alarms(int fd)
{
    uint8_t rx[259];

    if (exchange(fd, 0x14, 0x00,
                 NULL, 0, rx) != 22)
        return -1;

    int alarms = 0;

    for (int i = 0; i < 16; i++) {

        for (int bit = 0; bit < 8; bit++) {

            if (rx[5 + i] & (1u << bit)) {

                int id = i * 8 + bit;

                printf("Aktivni alarm: %d (0x%02X)\n",
                       id, id);

                alarms++;
            }
        }
    }

    return alarms;
}


// Spuštění fronty
int queue_start(int fd)
{
    uint8_t rx[259];

    return exchange(fd, 0xF0, 0x01,
                    NULL, 0, rx) == 6 ? 0 : -1;
}


// Zastavení fronty
int queue_stop(int fd)
{
    uint8_t rx[259];

    return exchange(fd, 0xF1, 0x01,
                    NULL, 0, rx) == 6 ? 0 : -1;
}


// Vymazání fronty
int queue_clear(int fd)
{
    uint8_t rx[259];

    return exchange(fd, 0xF5, 0x01,
                    NULL, 0, rx) == 6 ? 0 : -1;
}


// Čtení aktuálního indexu fronty
int queue_get_index(int fd, uint64_t *index)
{
    uint8_t rx[259];

    if (exchange(fd, 0xF6, 0x00,
                 NULL, 0, rx) != 14)
        return -1;

    *index = decode_uint64(rx + 5);

    return 0;
}


// Nastavení rychlosti a zrychlení PTP
int set_ptp_speed(int fd, float velocity,
                  float acceleration,
                  uint64_t *index)
{
    uint8_t rx[259];
    uint8_t params[8];

    encode_float(params, velocity);
    encode_float(params + 4, acceleration);

    if (exchange(fd, 0x53, 0x03,
                 params, sizeof(params), rx) != 14)
        return -1;

    *index = decode_uint64(rx + 5);

    printf("SPEED index: %" PRIu64 "\n", *index);

    return 0;
}


// Relativní lineární pohyb
int move_relative(int fd,
                  float dx, float dy,
                  float dz, float dr,
                  uint64_t *index)
{
    uint8_t rx[259];
    uint8_t params[17];

    // MOVL_INC - relativní lineární pohyb
    params[0] = 0x07;

    // Serializace relativních souřadnic
    encode_float(params + 1,  dx);
    encode_float(params + 5,  dy);
    encode_float(params + 9,  dz);
    encode_float(params + 13, dr);

    if (exchange(fd, 0x54, 0x03,
                 params, sizeof(params), rx) != 14)
        return -1;

    *index = decode_uint64(rx + 5);

    printf("MOVE index: %" PRIu64 "\n", *index);

    return 0;
}


// Monotónní čas v sekundách
double get_time(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);

    return ts.tv_sec + ts.tv_nsec / 1e9;
}


// Čekání na vykonání příkazu
int wait_for_index(int fd, uint64_t target)
{
    uint64_t current;
    double start = get_time();

    while (get_time() - start < COMMAND_TIMEOUT) {

        if (queue_get_index(fd, &current) < 0)
            return -1;

        printf("Aktualni index: %" PRIu64
               " / %" PRIu64 "\n",
               current, target);

        int alarms = get_alarms(fd);

        if (alarms < 0)
            return -1;

        if (alarms > 0) {
            fprintf(stderr, "Robot hlasi alarm!\n");
            return -1;
        }

        if (current == target)
            return 0;

        if (current > target) {
            fprintf(stderr, "Neocekavany index!\n");
            return -1;
        }

        usleep(200000);
    }

    fprintf(stderr, "Command timeout!\n");

    return -1;
}


// Výpočet prostorové odchylky
float position_error(const Pose *actual,
                     const Pose *target)
{
    float dx = actual->x - target->x;
    float dy = actual->y - target->y;
    float dz = actual->z - target->z;

    return sqrtf(dx * dx + dy * dy + dz * dz);
}


// Hlavní program
int main(void)
{
    uint64_t initial_index;
    uint64_t speed_index;
    uint64_t move_index;

    Pose initial;
    Pose target;
    Pose actual;

    // Relativní změna polohy
    Pose delta = {
        .x = 0.0f,
        .y = 10.0f,
        .z = 0.0f,
        .r = 0.0f
    };

    // Očekávaná poloha po experimentu 07
    Pose reference = {
        .x = 206.7f,
        .y = 0.0f,
        .z = 145.0f,
        .r = 0.0f
    };

    float velocity = 10.0f;
    float acceleration = 10.0f;

    int fd = open_dobot();

    if (fd < 0)
        return 1;


    printf("\n--- KONTROLA ALARMU ---\n");

    if (get_alarms(fd) != 0)
        goto error;

    printf("Zadne aktivni alarmy.\n");


    printf("\n--- STOP QUEUE ---\n");

    if (queue_stop(fd) < 0)
        goto error;


    printf("\n--- CLEAR QUEUE ---\n");

    if (queue_clear(fd) < 0)
        goto error;

    if (queue_get_index(fd, &initial_index) < 0)
        goto error;

    printf("Pocatecni index: %" PRIu64 "\n",
           initial_index);


    printf("\n--- NASTAVENI RYCHLOSTI ---\n");

    printf("Rychlost: %.1f %%\n", velocity);
    printf("Zrychleni: %.1f %%\n", acceleration);

    if (set_ptp_speed(fd, velocity, acceleration,
                      &speed_index) < 0)
        goto error;

    if (speed_index <= initial_index)
        goto error;

    if (queue_start(fd) < 0)
        goto error;

    if (wait_for_index(fd, speed_index) < 0)
        goto error;

    if (queue_stop(fd) < 0)
        goto error;


    printf("\n--- VYCHOZI POLOHA ---\n");

    if (get_pose(fd, &initial) < 0)
        goto error;

    print_pose(&initial);

    // Kontrola výchozí polohy experimentu
    if (position_error(&initial, &reference)
            > POSITION_TOLERANCE ||
        fabsf(initial.r - reference.r)
            > ROTATION_TOLERANCE) {

        fprintf(stderr,
                "Neocekavana vychozi poloha!\n");

        goto error;
    }


    printf("\n--- RELATIVNI ZMENA POLOHY ---\n");

    printf("dX: %+.3f mm\n", delta.x);
    printf("dY: %+.3f mm\n", delta.y);
    printf("dZ: %+.3f mm\n", delta.z);
    printf("dR: %+.3f deg\n", delta.r);


    // Výpočet očekávané cílové polohy
    target.x = initial.x + delta.x;
    target.y = initial.y + delta.y;
    target.z = initial.z + delta.z;
    target.r = initial.r + delta.r;

    printf("\n--- OCEKAVANA CILOVA POLOHA ---\n");

    print_pose(&target);


    // Potvrzení před vykonáním pohybu
    printf("\nZkontroluj volnou drahu robota.\n");
    printf("Pro vykonani pohybu napis ano: ");

    char confirmation[16];

    if (fgets(confirmation,
              sizeof(confirmation), stdin) == NULL ||
        strcmp(confirmation, "ano\n") != 0) {

        printf("Pohyb zrusen.\n");
        close(fd);

        return 0;
    }

    // Opětovná kontrola alarmů a polohy
    if (get_alarms(fd) != 0)
        goto error;

    Pose check;

    if (get_pose(fd, &check) < 0)
        goto error;

    if (position_error(&check, &initial)
            > POSITION_TOLERANCE ||
        fabsf(check.r - initial.r)
            > ROTATION_TOLERANCE) {

        fprintf(stderr,
                "Poloha robota se zmenila!\n");

        goto error;
    }


    printf("\n--- RELATIVNI POHYB ---\n");

    if (move_relative(fd,
                      delta.x,
                      delta.y,
                      delta.z,
                      delta.r,
                      &move_index) < 0)
        goto error;

    if (move_index <= speed_index)
        goto error;


    printf("\n--- START QUEUE ---\n");

    if (queue_start(fd) < 0)
        goto error;


    printf("\n--- CEKANI NA POHYB ---\n");

    if (wait_for_index(fd, move_index) < 0)
        goto error;


    printf("\n--- VYSLEDNA POLOHA ---\n");

    if (get_pose(fd, &actual) < 0)
        goto error;

    print_pose(&actual);

    if (get_alarms(fd) != 0)
        goto error;

    if (queue_stop(fd) < 0)
        goto error;


    printf("\n--- SKUTECNA ZMENA POLOHY ---\n");

    printf("dX: %+.3f mm\n", actual.x - initial.x);
    printf("dY: %+.3f mm\n", actual.y - initial.y);
    printf("dZ: %+.3f mm\n", actual.z - initial.z);
    printf("dR: %+.3f deg\n", actual.r - initial.r);


    printf("\n--- VYHODNOCENI ---\n");

    float dx = actual.x - target.x;
    float dy = actual.y - target.y;
    float dz = actual.z - target.z;
    float dr = actual.r - target.r;

    float deviation = position_error(&actual, &target);

    printf("Odchylka X: %+.3f mm\n", dx);
    printf("Odchylka Y: %+.3f mm\n", dy);
    printf("Odchylka Z: %+.3f mm\n", dz);
    printf("Odchylka R: %+.3f deg\n", dr);

    printf("Prostorova odchylka: %.4f mm\n",
           deviation);

    if (deviation > POSITION_TOLERANCE ||
        fabsf(dr) > ROTATION_TOLERANCE) {

        fprintf(stderr, "Cilova poloha nedosazena!\n");
        goto error;
    }

    printf("\nRelativni pohyb dokoncen bez alarmu.\n");
    printf("Cilova poloha dosazena v toleranci.\n");

    close(fd);

    return 0;


error:
    fprintf(stderr, "\nExperiment selhal!\n");

    if (queue_stop(fd) == 0) {

        if (queue_clear(fd) < 0)
            fprintf(stderr, "Frontu nelze vymazat!\n");

    } else {
        fprintf(stderr, "STOP nepotvrzen!\n");
    }

    close(fd);

    return 1;
}
