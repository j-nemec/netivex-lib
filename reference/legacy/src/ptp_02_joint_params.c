
#define _DEFAULT_SOURCE

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <errno.h>
#include <math.h>

#define PORT "/dev/ttyUSB0"
#define CMD_PTP_JOINT_PARAMS 0x50

typedef struct
{
    float velocity[4];
    float acceleration[4];

} PTPJointParams;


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
 * Otevreni a konfigurace serioveho portu.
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
    {
        perror("ioctl");
        close(fd);
        return -1;
    }

    if (tcgetattr(fd, &config) < 0)
    {
        perror("tcgetattr");
        close(fd);
        return -1;
    }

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
    {
        perror("tcsetattr");
        close(fd);
        return -1;
    }

    if (ioctl(fd, TIOCMBIC, &flags) < 0)
    {
        perror("ioctl");
        close(fd);
        return -1;
    }

    tcflush(fd, TCIFLUSH);

    return fd;
}


/*
 * Vypocet kontrolniho souctu.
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
 * Prijem kompletniho ramce podle LEN.
 */
int receive_frame(int fd,
                  uint8_t *rx,
                  size_t capacity)
{
    if (capacity < 6)
        return -1;

    if (read_all(fd, rx, 3) < 0)
    {
        printf("Chyba: timeout hlavicky.\n");
        return -1;
    }

    if (rx[0] != 0xAA || rx[1] != 0xAA)
    {
        printf("Chyba: neplatna hlavicka.\n");
        return -1;
    }

    if (rx[2] < 2)
    {
        printf("Chyba: neplatna delka.\n");
        return -1;
    }

    size_t total = (size_t)rx[2] + 4;

    if (total > capacity)
    {
        printf("Chyba: prilis dlouhy ramec.\n");
        return -1;
    }

    if (read_all(fd, rx + 3, total - 3) < 0)
    {
        printf("Chyba: nekompletni ramec.\n");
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
 * Vypis parametru jednotlivych kloubu.
 */
void print_joint_params(const PTPJointParams *params)
{
    printf("\n");
    printf("Kloub     Rychlost       Akcelerace\n");
    printf("---------------------------------------\n");

    for (int i = 0; i < 4; i++)
    {
        printf("J%d        %8.2f       %8.2f\n",
               i + 1,
               params->velocity[i],
               params->acceleration[i]);
    }

    printf("\n");
}


/*
 * Cteni parametru kloubu.
 */
int get_joint_params(int fd, PTPJointParams *params)
{
    uint8_t tx[] = {
        0xAA, 0xAA, 0x02,
        CMD_PTP_JOINT_PARAMS,
        0x00, 0xB0
    };

    uint8_t rx[259];

    print_frame("TX", tx, sizeof(tx));

    if (write_all(fd, tx, sizeof(tx)) < 0)
        return -1;

    int length = receive_frame(fd, rx, sizeof(rx));

    if (length != 38 ||
        rx[3] != CMD_PTP_JOINT_PARAMS ||
        rx[4] != 0x00)
    {
        printf("Neplatna odpoved GET.\n");
        return -1;
    }

    for (int i = 0; i < 4; i++)
    {
        params->velocity[i] =
        decode_float(rx + 5 + i * 4);

        params->acceleration[i] =
        decode_float(rx + 21 + i * 4);

        if (!isfinite(params->velocity[i]) ||
            !isfinite(params->acceleration[i]))
        {
            printf("Neplatna hodnota parametru.\n");
            return -1;
        }
    }

    return 0;
}


/*
 * Nastaveni parametru kloubu.
 */
int set_joint_params(int fd,
                     const PTPJointParams *params)
{
    uint8_t tx[38] = {
        0xAA, 0xAA, 0x22,
        CMD_PTP_JOINT_PARAMS,
        0x01
    };

    uint8_t rx[259];

    for (int i = 0; i < 4; i++)
    {
        if (!isfinite(params->velocity[i]) ||
            !isfinite(params->acceleration[i]) ||
            params->velocity[i] <= 0.0f ||
            params->acceleration[i] <= 0.0f)
        {
            printf("Neplatne parametry kloubu J%d.\n",
                   i + 1);

            return -1;
        }

        encode_float(tx + 5 + i * 4,
                     params->velocity[i]);

        encode_float(tx + 21 + i * 4,
                     params->acceleration[i]);
    }

    tx[37] = checksum(tx + 3, 34);

    print_frame("TX", tx, sizeof(tx));

    if (write_all(fd, tx, sizeof(tx)) < 0)
        return -1;

    int length = receive_frame(fd, rx, sizeof(rx));

    if (length != 6 ||
        rx[3] != CMD_PTP_JOINT_PARAMS ||
        rx[4] != 0x01)
    {
        printf("Neplatne potvrzeni SET.\n");
        return -1;
    }

    return 0;
}


/*
 * Porovnani pozadovanych a skutecnych parametru.
 */
int verify_joint_params(const PTPJointParams *expected,
                        const PTPJointParams *actual)
{
    int result = 0;

    for (int i = 0; i < 4; i++)
    {
        int velocity_ok =
        fabsf(expected->velocity[i] -
        actual->velocity[i]) < 0.001f;

        int acceleration_ok =
        fabsf(expected->acceleration[i] -
        actual->acceleration[i]) < 0.001f;

        printf("J%d: rychlost %s, akcelerace %s\n",
               i + 1,
               velocity_ok ? "OK" : "FAILED",
               acceleration_ok ? "OK" : "FAILED");

        if (!velocity_ok || !acceleration_ok)
            result = -1;
    }

    return result;
}


/*
 * Hlavni program.
 */
int main(void)
{
    _Static_assert(sizeof(float) == 4,
                   "Je vyzadovan 32bitovy float.");

    PTPJointParams original;
    PTPJointParams actual;

    const PTPJointParams target = {
        .velocity = {
            10.0f, 12.0f, 14.0f, 16.0f
        },

        .acceleration = {
            15.0f, 17.0f, 19.0f, 21.0f
        }
    };

    printf("=== DOBOT PTP JOINT PARAMS ===\n\n");

    int fd = serial_open();

    if (fd < 0)
        return 1;

    printf("Dobot pripojen.\n");


    printf("\n--- GET ORIGINAL PARAMS ---\n");

    if (get_joint_params(fd, &original) < 0)
    {
        printf("Cteni parametru selhalo.\n");
        close(fd);
        return 1;
    }

    print_joint_params(&original);


    printf("\n--- SET JOINT PARAMS ---\n");

    print_joint_params(&target);

    if (set_joint_params(fd, &target) < 0)
    {
        printf("Zapis parametru nepotvrzen.\n");
        close(fd);
        return 1;
    }

    printf("Nastaveni potvrzeno.\n");


    printf("\n--- GET NEW PARAMS ---\n");

    if (get_joint_params(fd, &actual) < 0)
    {
        printf("Zpetne cteni selhalo.\n");
        close(fd);
        return 1;
    }

    print_joint_params(&actual);


    printf("\n--- VERIFICATION ---\n");

    int result = verify_joint_params(&target, &actual);

    if (result == 0)
        printf("\nTEST: OK\n");
    else
        printf("\nTEST: FAILED\n");

    close(fd);

    printf("\nDobot odpojen.\n");

    return result == 0 ? 0 : 1;
}
