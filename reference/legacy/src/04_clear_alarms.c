#define _DEFAULT_SOURCE

#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/ioctl.h>

// Otevření a konfigurace sériového portu
int open_dobot(void)
{
    struct termios tty;
    int modem = TIOCM_DTR | TIOCM_RTS;

    int fd = open("/dev/ttyUSB0", O_RDWR | O_NOCTTY);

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


// Výpis rámce v HEX
void print_frame(const char *label,
                 const uint8_t *data, int length)
{
    printf("%s: ", label);

    for (int i = 0; i < length; i++)
        printf("%02X ", data[i]);

    printf("\n");
}


// Odeslání příkazu a příjem odpovědi
int exchange(int fd, uint8_t ctrl, uint8_t *rx)
{
    uint8_t tx[] = {
        0xAA, 0xAA, 0x02, 0x14, ctrl, 0x00
    };

    // Výpočet kontrolního součtu
    tx[5] = (uint8_t)(-(tx[3] + tx[4]));

    print_frame("TX", tx, sizeof(tx));

    if (write(fd, tx, sizeof(tx)) != sizeof(tx)) {
        fprintf(stderr, "Chyba odesilani.\n");
        return -1;
    }

    int total = 0;
    int expected = 3;

    // Nejprve přijmeme hlavičku a délku
    // Potom zbývající část rámce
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
    uint8_t checksum = 0;

    for (int i = 3; i < total; i++)
        checksum += rx[i];

    if (checksum != 0) {
        fprintf(stderr, "Neplatny checksum.\n");
        return -1;
    }

    // Kontrola ID a CTRL
    if (rx[3] != 0x14 || rx[4] != ctrl) {
        fprintf(stderr, "Neocekavana odpoved.\n");
        return -1;
    }

    printf("Checksum: OK\n");

    return total;
}


// Čtení alarmových stavů
int get_alarms(int fd)
{
    uint8_t rx[259];

    int length = exchange(fd, 0x00, rx);

    if (length != 22) {
        fprintf(stderr, "Neplatna delka odpovedi.\n");
        return -1;
    }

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

    printf("Pocet aktivnich alarmu: %d\n", alarms);

    return alarms;
}


// Vymazání alarmových stavů
int clear_alarms(int fd)
{
    uint8_t rx[259];

    int length = exchange(fd, 0x01, rx);

    if (length != 6) {
        fprintf(stderr, "Mazani nepotvrzeno.\n");
        return -1;
    }

    printf("Prikaz k mazani potvrzen.\n");

    return 0;
}


// Hlavní program
int main(void)
{
    int fd = open_dobot();

    if (fd < 0)
        return 1;

    printf("\n--- ALARMY PRED MAZANIM ---\n");

    int before = get_alarms(fd);

    if (before < 0) {
        close(fd);
        return 1;
    }

    printf("\n--- MAZANI ALARMU ---\n");

    if (clear_alarms(fd) < 0) {
        close(fd);
        return 1;
    }

    usleep(100000);

    printf("\n--- ALARMY PO MAZANI ---\n");

    int after = get_alarms(fd);

    close(fd);

    if (after < 0)
        return 1;

    printf("\n--- VYSLEDEK ---\n");

    printf("Pred mazanim: %d\n", before);
    printf("Po mazani:    %d\n", after);

    if (after != 0) {
        printf("Robot stale hlasi alarmy!\n");
        return 1;
    }

    if (before == 0)
        printf("Prikaz potvrzen, zadne aktivni alarmy.\n");
    else
        printf("Alarmy uspesne vymazany.\n");

    return 0;
}
