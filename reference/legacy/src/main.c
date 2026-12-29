
#define _DEFAULT_SOURCE

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/ioctl.h>

int main(void)
{
    struct termios config;
    int flags = TIOCM_DTR | TIOCM_RTS;

    // Otevreni portu
    int fd = open("/dev/ttyUSB0", O_RDWR | O_NOCTTY);

    if (fd < 0)
    {
        perror("open");
        return 1;
    }

    // Vypnuti DTR a RTS
    if (ioctl(fd, TIOCMBIC, &flags) < 0)
    {
        perror("ioctl");
        close(fd);
        return 1;
    }

    // Konfigurace serioveho portu
    if (tcgetattr(fd, &config) < 0)
    {
        perror("tcgetattr");
        close(fd);
        return 1;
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
        return 1;
    }

    if (ioctl(fd, TIOCMBIC, &flags) < 0)
    {
        perror("ioctl");
        close(fd);
        return 1;
    }

    tcflush(fd, TCIFLUSH);

    // GetPose
    uint8_t tx[] = {
        0xAA, 0xAA, 0x02, 0x0A, 0x00, 0xF6
    };

    uint8_t rx[38];

    // Odeslani prikazu
    if (write(fd, tx, sizeof(tx)) != sizeof(tx))
    {
        perror("write");
        close(fd);
        return 1;
    }

    // Prijem odpovedi
    size_t received = 0;

    while (received < sizeof(rx))
    {
        ssize_t n = read(fd, rx + received,
                         sizeof(rx) - received);

        if (n <= 0)
            break;

        received += n;
    }

    printf("Prijato: %zu bajtu\n", received);

    printf("RX: ");

    for (size_t i = 0; i < received; i++)
        printf("%02X ", rx[i]);

    printf("\n");

    // Kontrola ramce
    if (received != sizeof(rx) ||
        rx[0] != 0xAA ||
        rx[1] != 0xAA ||
        rx[2] != 0x22 ||
        rx[3] != 0x0A ||
        rx[4] != 0x00)
    {
        printf("Neplatny ramec\n");
        close(fd);
        return 1;
    }

    // Kontrola checksumu
    uint8_t checksum = 0;

    for (size_t i = 3; i < received; i++)
        checksum += rx[i];

    if (checksum != 0)
    {
        printf("Chyba checksumu\n");
        close(fd);
        return 1;
    }

    // Dekodovani souradnic
    float pose[8];

    memcpy(pose, rx + 5, sizeof(pose));

    printf("\n--- DOBOT POSE ---\n");

    printf("X:  %.3f mm\n", pose[0]);
    printf("Y:  %.3f mm\n", pose[1]);
    printf("Z:  %.3f mm\n", pose[2]);
    printf("R:  %.3f deg\n", pose[3]);

    printf("J1: %.3f deg\n", pose[4]);
    printf("J2: %.3f deg\n", pose[5]);
    printf("J3: %.3f deg\n", pose[6]);
    printf("J4: %.3f deg\n", pose[7]);

    close(fd);

    return 0;
}
