#define _DEFAULT_SOURCE

#include "serial.h"

#include <stddef.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <poll.h>
#include <limits.h>
#include <time.h>

#include <sys/vfs.h>
#include <linux/magic.h>

static int disable_modem_lines(int fd) {
    int modem = TIOCM_DTR | TIOCM_RTS;

    if (ioctl(fd, TIOCMBIC, &modem) == 0) return 0;

    int saved_errno = errno;

    if (saved_errno == ENOTTY) {
        struct statfs fs;

        if (fstatfs(fd, &fs) == 0 && fs.f_type == DEVPTS_SUPER_MAGIC) {

            // Virtual terminal has no physical modem lines.
            return 0;
        }
    }

    errno = saved_errno;

    return -1;
}

int nv_serial_open(nv_serial_t *serial, const char *device) {
    if (serial == NULL || device == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (serial->fd != -1) {
        errno = EBUSY;
        return -1;
    }

    // Open serial device
    int fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return -1;

    // Exclusive access
    if (ioctl(fd, TIOCEXCL) < 0) goto error;

    // Disable DTR and RTS
    if (disable_modem_lines(fd) < 0) goto error;

    // Read current settings
    struct termios tty;
    if (tcgetattr(fd, &tty) < 0) goto error;

    // Raw communication mode
    cfmakeraw(&tty);

    // Baud rate
    if (cfsetispeed(&tty, B115200) < 0) goto error;
    if (cfsetospeed(&tty, B115200) < 0) goto error;

    // 8 data bits, no parity, 1 stop bit
    tty.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
    tty.c_cflag |= CS8 | CLOCAL | CREAD;

    // Disable hardware flow control and HUPCL
    tty.c_cflag &= ~(CRTSCTS | HUPCL);

    // Disable software flow control
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);

    // Non-blocking communication
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    // Apply settings
    if (tcsetattr(fd, TCSANOW, &tty) < 0) goto error;

    // Ensure DTR and RTS remain disabled
    if (disable_modem_lines(fd) < 0) goto error;

    // Clear serial buffers
    if (tcflush(fd, TCIOFLUSH) < 0) goto error;

    serial->fd = fd;

    return 0;

error: {
    int saved_errno = errno;
    close(fd);
    errno = saved_errno;
    return -1;
}
}

int nv_serial_close(nv_serial_t *serial) {
    if (serial == NULL) {
        errno = EINVAL;
        return -1;
    }

    if (serial->fd < 0) return 0;

    int fd = serial->fd;
    serial->fd = -1;

    return close(fd);
}

static int monotonic_ms(int64_t *value) {
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) < 0) return -1;

    *value = (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;

    return 0;
}

int nv_serial_make_deadline(int timeout_ms, int64_t *deadline) {
    if (timeout_ms <= 0 || deadline == NULL) {
        errno = EINVAL;
        return -1;
    }

    int64_t now;
    if (monotonic_ms(&now) < 0) return -1;
    *deadline = now + timeout_ms;

    return 0;
}

int nv_serial_remaining_ms(int64_t deadline) {
    int64_t now;

    if (monotonic_ms(&now) < 0) return -1;
    if (deadline <= now) {
        errno = ETIMEDOUT;
        return -1;
    }

    int64_t remaining = deadline - now;

    return (remaining > INT_MAX) ? INT_MAX : (int)remaining;
}

static int wait_ready(int fd, short events, int64_t deadline) {
    for (;;) {
        int remaining = nv_serial_remaining_ms(deadline);

        if (remaining < 0) return -1;

        struct pollfd pfd = {.fd = fd, .events = events};

        int result = poll(&pfd, 1, remaining);

        if (result < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (result == 0) continue;
        if (pfd.revents & POLLNVAL) {
            errno = EBADF;
            return -1;
        }

        if (pfd.revents & (POLLERR | POLLHUP)) {
            errno = EIO;
            return -1;
        }

        if (pfd.revents & events) {
            return (nv_serial_remaining_ms(deadline) < 0) ? -1 : 0;
        }
    }
}

static int validate_io(const nv_serial_t *serial, const void *data, size_t length) {
    if (serial == NULL || (data == NULL && length > 0)) {
        errno = EINVAL;
        return -1;
    }

    if (serial->fd < 0) {
        errno = EBADF;
        return -1;
    }

    return 0;
}

int nv_serial_write_all(const nv_serial_t *serial, const uint8_t *data, size_t length, int64_t deadline) {
    if (validate_io(serial, data, length) < 0) return -1;

    size_t sent = 0;

    while (sent < length) {
        if (wait_ready(serial->fd, POLLOUT, deadline) < 0) return -1;

        ssize_t n = write(serial->fd, data + sent, length - sent);

        if (n > 0) {
            sent += (size_t)n;
        } else if (n == 0) {
            errno = EIO;
            return -1;
        } else if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
            return -1;
        }
    }

    return 0;
}

int nv_serial_read_exact(const nv_serial_t *serial, uint8_t *data, size_t length, int64_t deadline) {
    if (validate_io(serial, data, length) < 0) return -1;

    size_t received = 0;

    while (received < length) {
        if (wait_ready(serial->fd, POLLIN, deadline) < 0) return -1;

        ssize_t n = read(serial->fd, data + received, length - received);

        if (n > 0) {
            received += (size_t)n;
        } else if (n < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
            return -1;
        }
    }

    return 0;
}
