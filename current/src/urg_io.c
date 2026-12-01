#include "urg_c/urg_io.h"
#include <errno.h>
#include <poll.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

int64_t urg_monotonic_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

void urg_io_init(urg_io_t *io, const urg_io_options_t *options)
{
    const urg_io_options_t defaults = {2000, 1000, 0, 0};
    io->options = options ? *options : defaults;
    io->deadline_ns = 0;
    io->last_errno = 0;
    io->bytes_received = 0;
}

void urg_io_begin(urg_io_t *io, int timeout_ms)
{
    io->deadline_ns = urg_monotonic_ns() + (int64_t)timeout_ms * 1000000;
    io->last_errno = 0;
    io->bytes_received = 0;
}

int urg_io_check(urg_io_t *io)
{
    int error = 0;
    if (io->options.cancelled && io->options.cancelled(io->options.cancel_context)) {
        error = ECANCELED;
    } else if (io->deadline_ns && urg_monotonic_ns() >= io->deadline_ns) {
        error = ETIMEDOUT;
    }
    if (error) {
        errno = io->last_errno = error;
        return -1;
    }
    return 0;
}

int urg_io_wait(urg_io_t *io, int fd, short events)
{
    struct pollfd pfd = {fd, events, 0};
    if (fd < 0) {
        errno = io->last_errno = EBADF;
        return -1;
    }
    for (;;) {
        int timeout = 25;
        int ret;
        int64_t remaining;
        if (urg_io_check(io) < 0) {
            return -1;
        }
        remaining = (io->deadline_ns - urg_monotonic_ns() + 999999) / 1000000;
        if (io->deadline_ns && remaining < timeout) {
            timeout = remaining > 0 ? (int)remaining : 0;
        }
        ret = poll(&pfd, 1, timeout);
        if (ret < 0 && errno == EINTR) {
            continue;
        }
        if (ret < 0) {
            io->last_errno = errno;
            return -1;
        }
        if (ret > 0) {
            /* Let recv/read report EOF and the real socket error on HUP/ERR. */
            if (pfd.revents & POLLNVAL) {
                errno = io->last_errno = EBADF;
                return -1;
            }
            return 0;
        }
    }
}

int urg_io_write(urg_io_t *io, int fd, const char *data, int size, int socket_fd)
{
    int sent = 0;
    if (size < 0 || (!data && size)) {
        errno = io->last_errno = EINVAL;
        return -1;
    }
    while (sent < size) {
        ssize_t n;
        if (urg_io_wait(io, fd, POLLOUT) < 0) {
            return -1;
        }
        n = socket_fd ? send(fd, data + sent, size - sent, MSG_NOSIGNAL) :
            write(fd, data + sent, size - sent);
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            continue;
        }
        if (n <= 0) {
            errno = io->last_errno = n == 0 ? EPIPE : errno;
            return -1;
        }
        sent += (int)n;
    }
    return sent;
}
