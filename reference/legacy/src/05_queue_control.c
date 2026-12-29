#define _DEFAULT_SOURCE

#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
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
int exchange(int fd, uint8_t id,
             uint8_t ctrl, uint8_t *rx)
{
    uint8_t tx[] = {
        0xAA, 0xAA, 0x02, id, ctrl, 0x00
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

    // Příjem rámce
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
    if (rx[3] != id || rx[4] != ctrl) {
        fprintf(stderr, "Neocekavana odpoved.\n");
        return -1;
    }

    printf("Checksum: OK\n");

    return total;
}


// Spuštění vykonávání fronty
int queue_start(int fd)
{
    uint8_t rx[259];

    if (exchange(fd, 0xF0, 0x01, rx) != 6)
        return -1;

    printf("Spusteni fronty potvrzeno.\n");

    return 0;
}


// Zastavení vykonávání fronty
int queue_stop(int fd)
{
    uint8_t rx[259];

    if (exchange(fd, 0xF1, 0x01, rx) != 6)
        return -1;

    printf("Zastaveni fronty potvrzeno.\n");

    return 0;
}


// Vymazání fronty
int queue_clear(int fd)
{
    uint8_t rx[259];

    if (exchange(fd, 0xF5, 0x01, rx) != 6)
        return -1;

    printf("Vymazani fronty potvrzeno.\n");

    return 0;
}


// Čtení aktuálního indexu
int queue_get_index(int fd, uint64_t *index)
{
    uint8_t rx[259];

    if (exchange(fd, 0xF6, 0x00, rx) != 14)
        return -1;

    *index = 0;

    // Dekódování Little Endian
    for (int i = 0; i < 8; i++) {
        *index |= (uint64_t)rx[5 + i] << (8 * i);
    }

    printf("Aktualni index: %" PRIu64 "\n", *index);

    return 0;
}


// Hlavní program
int main(void)
{
    uint64_t index_before;
    uint64_t index_after;

    int fd = open_dobot();

    if (fd < 0)
        return 1;

    printf("\n--- STOP QUEUE ---\n");

    if (queue_stop(fd) < 0)
        goto error;

    printf("\n--- CLEAR QUEUE ---\n");

    if (queue_clear(fd) < 0)
        goto error;

    printf("\n--- GET CURRENT INDEX ---\n");

    if (queue_get_index(fd, &index_before) < 0)
        goto error;

    printf("\n--- START QUEUE ---\n");

    if (queue_start(fd) < 0)
        goto error;

    usleep(100000);

    printf("\n--- GET CURRENT INDEX ---\n");

    if (queue_get_index(fd, &index_after) < 0)
        goto error;

    printf("\n--- VYSLEDEK ---\n");

    printf("Index pred START: %" PRIu64 "\n",
           index_before);

    printf("Index po START:   %" PRIu64 "\n",
           index_after);

    if (index_before != index_after) {
        fprintf(stderr, "Neocekavana zmena indexu!\n");
        goto error;
    }

    printf("Vsechny prikazy potvrzeny.\n");
    printf("Index zustal beze zmeny.\n");

    close(fd);

    return 0;

error:
    fprintf(stderr, "Experiment selhal.\n");

    // Pokus o zastavení vykonávání fronty
    queue_stop(fd);

    close(fd);

    return 1;
}
