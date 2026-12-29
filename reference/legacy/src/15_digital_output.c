
#define _DEFAULT_SOURCE

#include <stdio.h>
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <errno.h>


// =============================================
// PRIJEM POZADOVANEHO POCTU BAJTU
// =============================================

int read_exact(int fd, uint8_t *buffer, size_t len)
{
    size_t received = 0;

    while (received < len)
    {
        ssize_t n = read(fd,
                         buffer + received,
                         len - received);

        if (n < 0 && errno == EINTR)
            continue;

        if (n <= 0)
            return -1;

        received += n;
    }

    return 0;
}


// =============================================
// ODESLANI PRIKAZU A PRIJEM ODPOVEDI
// =============================================

int send_command(int fd,
                 const uint8_t *tx,
                 size_t tx_len)
{
    uint8_t rx[259];

    printf("TX: ");

    for (size_t i = 0; i < tx_len; i++)
        printf("%02X ", tx[i]);

    printf("\n");

    // Odeslani celeho ramce
    size_t sent = 0;

    while (sent < tx_len)
    {
        ssize_t n = write(fd,
                          tx + sent,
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

    // Nejdrive prijmeme hlavicku a LEN
    if (read_exact(fd, rx, 3) != 0)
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

    // LEN + hlavicka + checksum
    size_t rx_len = rx[2] + 4u;

    // Prijem zbytku ramce
    if (read_exact(fd, rx + 3, rx_len - 3) != 0)
    {
        printf("Timeout dat.\n");
        return -1;
    }

    printf("RX: ");

    for (size_t i = 0; i < rx_len; i++)
        printf("%02X ", rx[i]);

    printf("\n");

    printf("Prijato: %zu bajtu\n", rx_len);

    // Kontrola ID a CTRL
    if (rx[3] != tx[3] ||
        rx[4] != tx[4])
    {
        printf("Neocekavany ID nebo CTRL.\n");
        return -1;
    }

    // Kontrola checksumu
    uint8_t checksum = 0;

    for (size_t i = 3; i < rx_len; i++)
        checksum += rx[i];

    if (checksum != 0)
    {
        printf("Chyba checksumu.\n");
        return -1;
    }

    printf("Checksum: OK\n");

    return 0;
}


// =============================================
// HLAVNI PROGRAM
// =============================================

int main(void)
{
    struct termios config;

    int flags = TIOCM_DTR | TIOCM_RTS;

    // Otevreni portu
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

    // Nacteni konfigurace
    if (tcgetattr(fd, &config) < 0)
    {
        perror("tcgetattr");
        close(fd);
        return 1;
    }

    cfmakeraw(&config);

    cfsetispeed(&config, B115200);
    cfsetospeed(&config, B115200);

    // 8N1
    config.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
    config.c_cflag |= CS8 | CLOCAL | CREAD;

    // Vypnuti rizeni toku
    config.c_cflag &= ~(CRTSCTS | HUPCL);
    config.c_iflag &= ~(IXON | IXOFF | IXANY);

    // Timeout 1 sekunda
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

    printf("Dobot pripojen.\n");


    // =========================================
    // KOMUNIKACNI RAMCE
    // =========================================

    // EIO13 HIGH
    uint8_t io_high[] = {
        0xAA, 0xAA, 0x04, 0x83,
        0x01, 0x0D, 0x01, 0x6E
    };

    // EIO13 LOW
    uint8_t io_low[] = {
        0xAA, 0xAA, 0x04, 0x83,
        0x01, 0x0D, 0x00, 0x6F
    };

    int result = 0;
    int state = 0;

    char input[32];


    // =========================================
    // VYCHOZI STAV LOW
    // =========================================

    printf("\n--- EIO13 LOW ---\n");

    if (send_command(fd, io_low,
        sizeof(io_low)) != 0)
    {
        result = 1;
        goto cleanup;
    }


    // =========================================
    // HLAVNI SMYCKA
    // =========================================

    while (1)
    {
        printf("\nPrikazany stav: %s\n",
               state ? "HIGH" : "LOW");

        printf("ENTER - zmena stavu\n");
        printf("q + ENTER - ukonceni\n");

        if (fgets(input, sizeof(input), stdin) == NULL)
            break;

        if (input[0] == 'q' || input[0] == 'Q')
            break;

        state = !state;

        if (state)
        {
            printf("\n--- EIO13 HIGH ---\n");

            if (send_command(fd, io_high,
                sizeof(io_high)) != 0)
            {
                result = 1;
                break;
            }
        }
        else
        {
            printf("\n--- EIO13 LOW ---\n");

            if (send_command(fd, io_low,
                sizeof(io_low)) != 0)
            {
                result = 1;
                break;
            }
        }
    }


    // =========================================
    // UKONCENI
    // =========================================

    cleanup:

    printf("\n--- FINAL EIO13 LOW ---\n");

    tcflush(fd, TCIFLUSH);

    if (send_command(fd, io_low,
        sizeof(io_low)) != 0)
    {
        printf("Vypnuti vystupu nepotvrzeno!\n");
        result = 1;
    }

    close(fd);

    printf("\nDobot odpojen.\n");

    return result;
}
