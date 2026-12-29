
#define _DEFAULT_SOURCE

#include <stdio.h>
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <errno.h>

// Odeslani prikazu a kontrola odpovedi
int send_command(int fd,
                 const uint8_t *tx,
                 size_t tx_len,
                 uint8_t *rx,
                 size_t rx_len)
{
    printf("TX: ");

    for (size_t i = 0; i < tx_len; i++)
        printf("%02X ", tx[i]);

    printf("\n");

    // Odeslani celeho ramce
    size_t sent = 0;

    while (sent < tx_len)
    {
        ssize_t n = write(fd, tx + sent,
                          tx_len - sent);

        if (n < 0 && errno == EINTR)
            continue;

        if (n <= 0)
        {
            printf("Chyba odesilani.\n");
            return -1;
        }

        sent += n;
    }

    // Prijem odpovedi
    size_t received = 0;

    while (received < rx_len)
    {
        ssize_t n = read(fd,
                         rx + received,
                         rx_len - received);

        if (n < 0 && errno == EINTR)
            continue;

        if (n <= 0)
            break;

        received += n;
    }

    printf("RX: ");

    for (size_t i = 0; i < received; i++)
        printf("%02X ", rx[i]);

    printf("\n");

    // Kontrola ramce
    if (received != rx_len ||
        rx[0] != 0xAA ||
        rx[1] != 0xAA ||
        rx[2] + 4u != received ||
        rx[3] != tx[3] ||
        rx[4] != tx[4])
    {
        printf("Neplatny ramec.\n");
        return -1;
    }

    // Kontrola checksumu
    uint8_t checksum = 0;

    for (size_t i = 3; i < received; i++)
        checksum += rx[i];

    if (checksum != 0)
    {
        printf("Chyba checksumu.\n");
        return -1;
    }

    printf("Checksum: OK\n");

    return 0;
}


// Hlavni program
int main(void)
{
    struct termios config;
    int flags = TIOCM_DTR | TIOCM_RTS;

    int fd = open("/dev/ttyUSB0",
                  O_RDWR | O_NOCTTY);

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

    // Komunikacni ramce
    uint8_t suction_on[] = {
        0xAA, 0xAA, 0x04, 0x3E,
        0x01, 0x01, 0x01, 0xBF
    };

    uint8_t suction_off[] = {
        0xAA, 0xAA, 0x04, 0x3E,
        0x01, 0x01, 0x00, 0xC0
    };

    uint8_t suction_disable[] = {
        0xAA, 0xAA, 0x04, 0x3E,
        0x01, 0x00, 0x00, 0xC1
    };

    uint8_t suction_get[] = {
        0xAA, 0xAA, 0x02, 0x3E,
        0x00, 0xC2
    };

    uint8_t rx_set[6];
    uint8_t rx_get[8];

    int result = 0;

    // Zapnuti prisavky
    printf("\nENTER - zapnuti prisavky\n");

    if (getchar() == EOF)
    {
        close(fd);
        return 1;
    }

    printf("\n--- SUCTION ON ---\n");

    if (send_command(fd, suction_on,
        sizeof(suction_on),
                     rx_set, sizeof(rx_set)) != 0)
    {
        result = 1;
        goto cleanup;
    }

    // Cteni stavu
    printf("\n--- GET SUCTION STATE ---\n");

    if (send_command(fd, suction_get,
        sizeof(suction_get),
                     rx_get, sizeof(rx_get)) == 0)
    {
        printf("Enable: %u\n", (unsigned)rx_get[5]);
        printf("Suck:   %u\n", (unsigned)rx_get[6]);

        if (rx_get[5] != 1 || rx_get[6] != 1)
        {
            result = 1;
            goto cleanup;
        }
    }
    else
    {
        result = 1;
        goto cleanup;
    }

    // Cekani na uzivatele
    printf("\nENTER - vypnuti prisavky\n");
    getchar();

    cleanup:

    // Vypnuti prisavky i pri chybe komunikace
    printf("\n--- SUCTION OFF ---\n");

    if (send_command(fd, suction_off,
        sizeof(suction_off),
                     rx_set, sizeof(rx_set)) != 0)
    {
        result = 1;
    }

    // Deaktivace ovladani
    printf("\n--- SUCTION DISABLE ---\n");

    if (send_command(fd, suction_disable,
        sizeof(suction_disable),
                     rx_set, sizeof(rx_set)) != 0)
    {
        result = 1;
    }

    // Zaverecna kontrola stavu
    printf("\n--- GET SUCTION STATE ---\n");

    if (send_command(fd, suction_get,
        sizeof(suction_get),
                     rx_get, sizeof(rx_get)) == 0)
    {
        printf("Enable: %u\n", (unsigned)rx_get[5]);
        printf("Suck:   %u\n", (unsigned)rx_get[6]);

        if (rx_get[5] != 0 || rx_get[6] != 0)
            result = 1;
    }
    else
    {
        result = 1;
    }

    close(fd);

    if (result != 0)
        printf("\nChyba - zkontroluj prisavku!\n");
    else
        printf("\nTest dokoncen.\n");

    return result;
}
