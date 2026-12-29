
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
#define CMD_PTP_COORDINATE_PARAMS 0x51


typedef struct
{
    float xyzVelocity;
    float rVelocity;
    float xyzAcceleration;
    float rAcceleration;

} PTPCoordinateParams;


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
 * Kontrola hodnot parametru.
 */
int validate_params(const PTPCoordinateParams *params)
{
    return
    isfinite(params->xyzVelocity) &&
    isfinite(params->rVelocity) &&
    isfinite(params->xyzAcceleration) &&
    isfinite(params->rAcceleration);
}


/*
 * Vypis kartézskych parametru.
 */
void print_coordinate_params(
    const PTPCoordinateParams *params)
{
    printf("\n");

    printf("XYZ rychlost:   %8.2f mm/s\n",
           params->xyzVelocity);

    printf("R rychlost:     %8.2f deg/s\n",
           params->rVelocity);

    printf("XYZ akcelerace: %8.2f mm/s^2\n",
           params->xyzAcceleration);

    printf("R akcelerace:   %8.2f deg/s^2\n",
           params->rAcceleration);

    printf("\n");
}


/*
 * Cteni kartézskych parametru.
 */
int get_coordinate_params(
    int fd,
    PTPCoordinateParams *params)
{
    uint8_t tx[] = {
        0xAA, 0xAA, 0x02,
        CMD_PTP_COORDINATE_PARAMS,
        0x00, 0xAF
    };

    uint8_t rx[259];

    print_frame("TX", tx, sizeof(tx));

    if (write_all(fd, tx, sizeof(tx)) < 0)
        return -1;

    int length = receive_frame(fd, rx, sizeof(rx));

    if (length != 22 ||
        rx[3] != CMD_PTP_COORDINATE_PARAMS ||
        rx[4] != 0x00)
    {
        printf("Neplatna odpoved GET.\n");
        return -1;
    }

    params->xyzVelocity =
    decode_float(rx + 5);

    params->rVelocity =
    decode_float(rx + 9);

    params->xyzAcceleration =
    decode_float(rx + 13);

    params->rAcceleration =
    decode_float(rx + 17);

    if (!validate_params(params))
    {
        printf("Neplatne hodnoty parametru.\n");
        return -1;
    }

    return 0;
}


/*
 * Nastaveni kartézskych parametru.
 */
int set_coordinate_params(
    int fd,
    const PTPCoordinateParams *params)
{
    if (!validate_params(params) ||
        params->xyzVelocity <= 0.0f ||
        params->rVelocity <= 0.0f ||
        params->xyzAcceleration <= 0.0f ||
        params->rAcceleration <= 0.0f)
    {
        printf("Neplatne parametry.\n");
        return -1;
    }

    uint8_t tx[22] = {
        0xAA, 0xAA, 0x12,
        CMD_PTP_COORDINATE_PARAMS,
        0x01
    };

    uint8_t rx[259];

    encode_float(tx + 5,
                 params->xyzVelocity);

    encode_float(tx + 9,
                 params->rVelocity);

    encode_float(tx + 13,
                 params->xyzAcceleration);

    encode_float(tx + 17,
                 params->rAcceleration);

    tx[21] = checksum(tx + 3, 18);

    print_frame("TX", tx, sizeof(tx));

    if (write_all(fd, tx, sizeof(tx)) < 0)
        return -1;

    int length = receive_frame(fd, rx, sizeof(rx));

    if (length != 6 ||
        rx[3] != CMD_PTP_COORDINATE_PARAMS ||
        rx[4] != 0x01)
    {
        printf("Neplatne potvrzeni SET.\n");
        return -1;
    }

    return 0;
}


/*
 * Porovnani pozadovanych a skutecnych hodnot.
 */
int verify_coordinate_params(
    const PTPCoordinateParams *expected,
    const PTPCoordinateParams *actual)
{
    int xyz_velocity_ok =
    fabsf(expected->xyzVelocity -
    actual->xyzVelocity) < 0.001f;

    int r_velocity_ok =
    fabsf(expected->rVelocity -
    actual->rVelocity) < 0.001f;

    int xyz_acceleration_ok =
    fabsf(expected->xyzAcceleration -
    actual->xyzAcceleration) < 0.001f;

    int r_acceleration_ok =
    fabsf(expected->rAcceleration -
    actual->rAcceleration) < 0.001f;

    printf("XYZ rychlost:   %s\n",
           xyz_velocity_ok ? "OK" : "FAILED");

    printf("R rychlost:     %s\n",
           r_velocity_ok ? "OK" : "FAILED");

    printf("XYZ akcelerace: %s\n",
           xyz_acceleration_ok ? "OK" : "FAILED");

    printf("R akcelerace:   %s\n",
           r_acceleration_ok ? "OK" : "FAILED");

    return
    xyz_velocity_ok &&
    r_velocity_ok &&
    xyz_acceleration_ok &&
    r_acceleration_ok ? 0 : -1;
}


/*
 * Hlavni program.
 */
int main(void)
{
    _Static_assert(sizeof(float) == 4,
                   "Je vyzadovan 32bitovy float.");

    PTPCoordinateParams original;
    PTPCoordinateParams actual;

    const PTPCoordinateParams target = {
        .xyzVelocity = 50.0f,
        .rVelocity = 30.0f,
        .xyzAcceleration = 40.0f,
        .rAcceleration = 20.0f
    };

    printf("=== DOBOT PTP COORDINATE PARAMS ===\n\n");

    int fd = serial_open();

    if (fd < 0)
        return 1;

    printf("Dobot pripojen.\n");


    printf("\n--- GET ORIGINAL PARAMS ---\n");

    if (get_coordinate_params(fd, &original) < 0)
    {
        printf("Cteni parametru selhalo.\n");
        close(fd);
        return 1;
    }

    print_coordinate_params(&original);


    printf("\n--- SET COORDINATE PARAMS ---\n");

    print_coordinate_params(&target);

    if (set_coordinate_params(fd, &target) < 0)
    {
        printf("Zapis parametru nepotvrzen.\n");
        close(fd);
        return 1;
    }

    printf("Nastaveni potvrzeno.\n");


    printf("\n--- GET NEW PARAMS ---\n");

    if (get_coordinate_params(fd, &actual) < 0)
    {
        printf("Zpetne cteni selhalo.\n");
        close(fd);
        return 1;
    }

    print_coordinate_params(&actual);


    printf("\n--- VERIFICATION ---\n");

    int result =
    verify_coordinate_params(&target, &actual);

    if (result == 0)
        printf("\nTEST: OK\n");
    else
        printf("\nTEST: FAILED\n");

    close(fd);

    printf("\nDobot odpojen.\n");

    return result == 0 ? 0 : 1;
}
