#include "urg_c/urg_serial.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <unistd.h>

int serial_set_baudrate(urg_serial_t *serial, long baud)
{
    speed_t speed;
    switch (baud) {
    case 4800: speed = B4800; break;
    case 9600: speed = B9600; break;
    case 19200: speed = B19200; break;
    case 38400: speed = B38400; break;
    case 57600: speed = B57600; break;
    case 115200: speed = B115200; break;
    default: errno = EINVAL; return -1;
    }
    if (cfsetospeed(&serial->sio, speed) < 0 || cfsetispeed(&serial->sio, speed) < 0 ||
        tcsetattr(serial->fd, TCSANOW, &serial->sio) < 0) {
        return -1;
    }
    /* Only during initial baud negotiation, never to recover an active stream. */
    if (tcflush(serial->fd, TCIOFLUSH) < 0) { return -1; }
    ring_clear(&serial->ring);
    serial->has_last_ch = 0;
    return 0;
}

int serial_open_options(urg_serial_t *serial, const char *device, long baud, urg_io_t *io)
{
    int error;
    serial->fd = -1;
    serial->has_last_ch = 0;
    ring_initialize(&serial->ring, serial->buffer, RING_BUFFER_SIZE_SHIFT);
    urg_io_init(&serial->local_io, NULL);
    serial->io = io ? io : &serial->local_io;
    serial->fd = open(device, O_RDWR | O_NONBLOCK | O_NOCTTY | O_CLOEXEC);
    if (serial->fd < 0) { return -1; }
    if (tcgetattr(serial->fd, &serial->sio) < 0) { goto fail; }
    cfmakeraw(&serial->sio);
    serial->sio.c_cflag |= CREAD | CLOCAL;
    serial->sio.c_cc[VMIN] = 0;
    serial->sio.c_cc[VTIME] = 0;
    if (serial_set_baudrate(serial, baud) < 0) { goto fail; }
    return 0;
fail:
    error = errno;
    serial_close(serial);
    errno = serial->io->last_errno = error;
    return -1;
}

int serial_open(urg_serial_t *serial, const char *device, long baud)
{
    return serial_open_options(serial, device, baud, NULL);
}

void serial_close(urg_serial_t *serial)
{
    if (serial->fd >= 0) {
        close(serial->fd);
        serial->fd = -1;
    }
}

int serial_write(urg_serial_t *serial, const char *data, int size)
{
    return urg_io_write(serial->io, serial->fd, data, size, 0);
}

int serial_read(urg_serial_t *serial, char *data, int size, int timeout)
{
    char buffer[RING_BUFFER_SIZE - 1];
    int n;
    (void)timeout;
    if (!data || size <= 0) { return 0; }
    if (urg_io_check(serial->io) < 0) { return -1; }
    n = ring_read(&serial->ring, data, size);
    if (n) { serial->io->bytes_received += n; return n; }
    for (;;) {
        ssize_t got;
        if (urg_io_wait(serial->io, serial->fd, POLLIN) < 0) { return -1; }
        got = read(serial->fd, buffer, sizeof(buffer));
        if (got < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) { continue; }
        if (got <= 0) {
            errno = serial->io->last_errno = got == 0 ? EIO : errno;
            return -1;
        }
        ring_write(&serial->ring, buffer, (int)got);
        n = ring_read(&serial->ring, data, size);
        serial->io->bytes_received += n;
        return n;
    }
}

int serial_readline(urg_serial_t *serial, char *data, int size, int timeout)
{
    int i = 0;
    if (!data || size < 2) { errno = EINVAL; return -1; }
    data[0] = '\0';
    for (;;) {
        char ch;
        if (serial_read(serial, &ch, 1, timeout) != 1) { data[i] = '\0'; return -1; }
        if (ch == '\n') { data[i] = '\0'; return i; }
        if (ch == '\r' || ch == '\0') { errno = EPROTO; return -1; }
        if (i >= size - 1) {
            data[i] = '\0';
            errno = serial->io->last_errno = EMSGSIZE;
            return -1;
        }
        data[i++] = ch;
    }

}

int serial_error(urg_serial_t *serial, char *message, int size)
{
    if (size > 0) {
        const char *error = strerror(serial->io->last_errno);
        size_t n = strlen(error);
        if (n >= (size_t)size) { n = (size_t)size - 1; }
        memcpy(message, error, n);
        message[n] = '\0';
    }
    return serial->io->last_errno;
}
