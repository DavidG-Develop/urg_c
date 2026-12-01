#ifndef URG_IO_H
#define URG_IO_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef int (*urg_cancel_fn)(void *);
typedef struct {
    int connection_timeout_ms;
    int read_timeout_ms;
    urg_cancel_fn cancelled;
    void *cancel_context;
} urg_io_options_t;

typedef struct {
    urg_io_options_t options;
    int64_t deadline_ns;
    int last_errno;
    int bytes_received;
} urg_io_t;

int64_t urg_monotonic_ns(void);
void urg_io_init(urg_io_t *io, const urg_io_options_t *options);
void urg_io_begin(urg_io_t *io, int timeout_ms);
int urg_io_check(urg_io_t *io);
int urg_io_wait(urg_io_t *io, int fd, short events);
int urg_io_write(urg_io_t *io, int fd, const char *data, int size, int socket_fd);
#ifdef __cplusplus
}
#endif
#endif
