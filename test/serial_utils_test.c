#define _POSIX_C_SOURCE 200809L
#include <stdlib.h>
#include <pthread.h>
#include <string.h>

/* Exercise the compiled implementation's bounded cache, including saturation. */
#include "../current/src/urg_serial_utils_linux.c"

#define REQUIRE(expression) do { if (!(expression)) { abort(); } } while (0)

static pthread_barrier_t barrier;

static void *enumerate_thread(void *argument)
{
    const char *name = argument;
    char expected[DEVICE_NAME_SIZE];
    found_ports_size = 0;
    check_base_name("/dev", name);
    snprintf(expected, sizeof(expected), "/dev/%s", name);
    pthread_barrier_wait(&barrier);
    REQUIRE(found_ports_size == 1);
    REQUIRE(!strcmp(urg_serial_port_name(0), expected));
    return NULL;
}

static int descriptors(void)
{
    int count = 0;
    struct dirent *entry;
    DIR *directory = opendir("/proc/self/fd");
    REQUIRE(directory);
    while ((entry = readdir(directory))) {
        if (strcmp(entry->d_name, ".") && strcmp(entry->d_name, "..")) { ++count; }
    }
    closedir(directory);
    return count;
}

int main(void)
{
    int i;
    int initial;
    pthread_t first, second;
    found_ports_size = 0;
    for (i = 0; i < MAX_PORTS * 10; ++i) { check_base_name("/dev", "ttyUSB_test"); }
    REQUIRE(found_ports_size == MAX_PORTS);
    REQUIRE(!strcmp(urg_serial_port_name(MAX_PORTS), ""));
    initial = descriptors();
    for (i = 0; i < 1000; ++i) { urg_serial_find_port(); }
    REQUIRE(descriptors() == initial);
    REQUIRE(pthread_barrier_init(&barrier, NULL, 2) == 0);
    REQUIRE(pthread_create(&first, NULL, enumerate_thread, "ttyUSB_first") == 0);
    REQUIRE(pthread_create(&second, NULL, enumerate_thread, "ttyUSB_second") == 0);
    pthread_join(first, NULL);
    pthread_join(second, NULL);
    pthread_barrier_destroy(&barrier);
    return 0;
}
