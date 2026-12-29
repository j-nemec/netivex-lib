#define _DEFAULT_SOURCE

#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/ioctl.h>

int main(void)
{
    int fd;
    struct termios tty;

    uint8_t tx[] = {
        0xAA, 0xAA, 0x02, 0x14, 0x00, 0xEC
    };

    uint8_t rx[22];
    int total = 0;
    int modem = TIOCM_DTR | TIOCM_RTS;

    // Otevření sériového portu
    fd = open("/dev/ttyUSB0", O_RDWR | O_NOCTTY);

    if (fd < 0) {
        perror("open");
        return 1;
    }

    // Vypnutí DTR a RTS
    ioctl(fd, TIOCMBIC, &modem);

    // Konfigurace sériového portu
    if (tcgetattr(fd, &tty) < 0) {
        perror("tcgetattr");
        close(fd);
        return 1;
    }

    cfmakeraw(&tty);

    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    tty.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
    tty.c_cflag |= CS8 | CLOCAL | CREAD;
    tty.c_cflag &= ~(CRTSCTS | HUPCL);

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 10;

    if (tcsetattr(fd, TCSANOW, &tty) < 0) {
        perror("tcsetattr");
        close(fd);
        return 1;
    }

    ioctl(fd, TIOCMBIC, &modem);

    tcflush(fd, TCIOFLUSH);

    // Odeslání příkazu
    printf("TX: ");

    for (int i = 0; i < sizeof(tx); i++)
        printf("%02X ", tx[i]);

    printf("\n");

    if (write(fd, tx, sizeof(tx)) != sizeof(tx)) {
        fprintf(stderr, "Chyba odesilani.\n");
        close(fd);
        return 1;
    }

    // Příjem odpovědi
    while (total < sizeof(rx)) {

        int n = read(fd, rx + total,
                     sizeof(rx) - total);

        if (n < 0) {
            perror("read");
            close(fd);
            return 1;
        }

        if (n == 0)
            break;

        total += n;
    }

    close(fd);

    // Výpis přijatého rámce
    printf("RX: ");

    for (int i = 0; i < total; i++)
        printf("%02X ", rx[i]);

    printf("\n");
    printf("Prijato: %d bajtu\n", total);

    // Kontrola délky rámce
    if (total != sizeof(rx)) {
        printf("Chyba: neuplny ramec.\n");
        return 1;
    }

    // Kontrola hlavičky, délky, ID a CTRL
    if (rx[0] != 0xAA ||
        rx[1] != 0xAA ||
        rx[2] != 0x12 ||
        rx[3] != 0x14 ||
        rx[4] != 0x00) {

        printf("Chyba: neplatny ramec.\n");
        return 1;
    }

    // Kontrola kontrolního součtu
    uint8_t checksum = 0;

    for (int i = 3; i < total; i++)
        checksum += rx[i];

    if (checksum != 0) {
        printf("Chyba: neplatny checksum.\n");
        return 1;
    }

    printf("Checksum: OK\n");

    // Dekódování alarmových bitů
    int alarms = 0;

    printf("\n--- ALARMY ROBOTA ---\n");

    for (int i = 0; i < 16; i++) {

        for (int bit = 0; bit < 8; bit++) {

            if (rx[5 + i] & (1u << bit)) {

                int alarm_id = i * 8 + bit;

                printf("Aktivni alarm: %d (0x%02X)\n",
                       alarm_id, alarm_id);

                alarms++;
            }
        }
    }

    if (alarms == 0)
        printf("Zadne aktivni alarmy.\n");
    else
        printf("Pocet aktivnich alarmu: %d\n", alarms);

    return 0;
}
