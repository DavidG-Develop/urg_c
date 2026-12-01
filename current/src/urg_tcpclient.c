#include "urg_c/urg_tcpclient.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <unistd.h>

int tcpclient_open_options(urg_tcpclient_t *cli, const char *ip, int port, urg_io_t *io)
{
    cli->sock_desc = -1;
    cli->pushed_back = -1;
    ring_initialize(&cli->rb, cli->buf, RB_BITSHIFT);
    urg_io_init(&cli->local_io, NULL);
    cli->io = io ? io : &cli->local_io;
    memset(&cli->server_addr, 0, sizeof(cli->server_addr));
    cli->server_addr.sin_family = AF_INET;
    cli->server_addr.sin_port = htons(port);
    cli->sock_addr_size = sizeof(cli->server_addr);
    if (!strcmp(ip, "localhost")) {
        ip = "127.0.0.1";
    }
    if (port < 1 || port > 65535 || inet_pton(AF_INET, ip, &cli->server_addr.sin_addr) != 1) {
        errno = EINVAL;
        return -1;
    }
    cli->sock_desc = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (cli->sock_desc < 0) {
        return -1;
    }
    return tcpclient_connect(cli);
}

/* Complete the nonblocking connect after per-connection options are installed. */
int tcpclient_connect(urg_tcpclient_t *cli)
{
    int error = 0;
    socklen_t size = sizeof(error);
    urg_io_begin(cli->io, cli->io->options.connection_timeout_ms);
    if (connect(cli->sock_desc, (struct sockaddr *)&cli->server_addr,
        sizeof(cli->server_addr)) < 0) {
        if (errno != EINPROGRESS && errno != EINTR) {
            goto fail;
        }
        if (urg_io_wait(cli->io, cli->sock_desc, POLLOUT) < 0) {
            goto fail;
        }
        if (getsockopt(cli->sock_desc, SOL_SOCKET, SO_ERROR, &error, &size) < 0) {
            goto fail;
        }
        if (error) {
            errno = error;
            goto fail;
        }
    }
    return 0;
fail:
    error = errno;
    tcpclient_close(cli);
    errno = cli->io->last_errno = error;
    return -1;
}

void tcpclient_close(urg_tcpclient_t *cli)
{
    if (cli->sock_desc >= 0) {
        /* Close is never retried after EINTR: the descriptor may already be reused. */
        close(cli->sock_desc);
        cli->sock_desc = -1;
    }
}

int tcpclient_read(urg_tcpclient_t *cli, char *data, int size, int timeout)
{
    int n;
    char buffer[BUFSIZE];
    (void)timeout;  /* one shared deadline covers the entire protocol operation */
    if (!data || size <= 0) {
        return 0;
    }
    if (urg_io_check(cli->io) < 0) {
        return -1;
    }
    n = ring_read(&cli->rb, data, size);
    if (n) {
        cli->io->bytes_received += n;
        return n;
    }
    for (;;) {
        ssize_t got;
        if (urg_io_wait(cli->io, cli->sock_desc, POLLIN) < 0) {
            return -1;
        }
        got = recv(cli->sock_desc, buffer, sizeof(buffer), 0);
        if (got < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            continue;
        }
        if (got <= 0) {
            errno = cli->io->last_errno = got == 0 ? ECONNRESET : errno;
            return -1;
        }
        ring_write(&cli->rb, buffer, (int)got);
        n = ring_read(&cli->rb, data, size);
        cli->io->bytes_received += n;
        return n;
    }
}

int tcpclient_write(urg_tcpclient_t *cli, const char *data, int size)
{
    return urg_io_write(cli->io, cli->sock_desc, data, size, 1);
}

int tcpclient_error(urg_tcpclient_t *cli, char *message, int size)
{
    if (size > 0) {
        const char *error = strerror(cli->io->last_errno);
        size_t n = strlen(error);
        if (n >= (size_t)size) { n = (size_t)size - 1; }
        memcpy(message, error, n);
        message[n] = '\0';
    }
    return cli->io->last_errno;
}

int tcpclient_readline(urg_tcpclient_t *cli, char *data, int size, int timeout)
{
    int i = 0;
    if (!data || size < 2) { errno = EINVAL; return -1; }
    data[0] = '\0';
    for (;;) {
        char ch;
        if (tcpclient_read(cli, &ch, 1, timeout) != 1) {
            data[i] = '\0';
            return -1;
        }
        if (ch == '\n') { data[i] = '\0'; return i; }
        if (ch == '\r' || ch == '\0') { errno = EPROTO; return -1; }
        if (i >= size - 1) {
            data[i] = '\0';
            errno = cli->io->last_errno = EMSGSIZE;
            return -1;
        }
        data[i++] = ch;
    }

}

int tcpclient_open(urg_tcpclient_t *cli, const char *ip, int port)
{
    return tcpclient_open_options(cli, ip, port, NULL);
}
